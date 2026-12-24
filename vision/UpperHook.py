"""Depth-led upper-hook estimation. No ROS/camera dependency; coordinates in mm."""
import math

import cv2
import numpy as np
from HookGeometry import sample_shaft_depth


DEFAULTS = {
    'roi': [200, 300, 750, 700],
    'depth_min_mm': 200., 'depth_max_mm': 420.,
    'min_span_px': 250., 'min_width_px': 10., 'max_width_px': 95.,
    'min_rows': 25, 'min_inlier_ratio': .8, 'max_residual_px': 2.,
    'max_angle_deg': 30., 'max_extrapolation_ratio': .5,
    'depth_bin_px': 10, 'min_depth_bins': 8, 'min_depth_samples': 5,
    'max_depth_residual_mm': 3., 'rgb_check': True,
    'rgb_max_disagreement_px': 3., 'consensus_px': 3.,
    'consensus_mm': 3.,
    'short_min_span_px': 80., 'short_max_extrapolation_ratio': 3.,
    'edge_max_residual_px': 1.5, 'rgb_direction_tolerance': .03,
    'segment_window_px': 60, 'segment_step_px': 20, 'segment_bin_px': 10,
    'segment_residual_px': 3., 'segment_min_windows': 2,
    'merge_angle_deg': 5., 'merge_gap_px': 80., 'merge_offset_px': 10.,
    'merge_depth_mm': 10.,
    'segment_min_coverage': .4,
    'segment_direction_tolerance': .04,
    'rgb_track_slope_tolerance': .1,
    'sparse_min_pixels': 50, 'sparse_min_bands': 3,
    'sparse_min_span_px': 80.,
}


def validate_options(options=None):
    """Reject typos and unusable thresholds before starting camera work."""
    if options is None:
        options = {}
    if not isinstance(options, dict) or set(options) - set(DEFAULTS):
        raise ValueError('upperHookOptions must contain only known option names')
    config = dict(DEFAULTS, **options)
    roi = config['roi']
    if (not isinstance(roi, (list, tuple)) or len(roi) != 4
            or any(type(v) is not int for v in roi)
            or not (0 <= roi[0] < roi[2] and 0 <= roi[1] < roi[3])):
        raise ValueError('upper hook roi must be [x0, y0, x1, y1] integers')
    if type(config['rgb_check']) is not bool:
        raise ValueError('rgb_check must be boolean')
    for key, value in config.items():
        if key in ('roi', 'rgb_check'):
            continue
        if (isinstance(value, bool) or not isinstance(value, (float, int))
                or not math.isfinite(value) or value <= 0):
            raise ValueError(key + ' must be a positive finite number')
    for key in ('min_rows', 'depth_bin_px', 'min_depth_bins', 'min_depth_samples',
                'segment_window_px', 'segment_step_px', 'segment_bin_px', 'segment_min_windows',
                'sparse_min_pixels', 'sparse_min_bands'):
        if type(config[key]) is not int:
            raise ValueError(key + ' must be an integer')
    if (not 0 < config['min_inlier_ratio'] <= 1 or not 0 < config['segment_min_coverage'] <= 1
            or config['max_angle_deg'] >= 90
            or config['depth_min_mm'] >= config['depth_max_mm']
            or config['min_width_px'] > config['max_width_px']):
        raise ValueError('inconsistent upper hook thresholds')
    return config


def robust_line(y, values, tolerance):
    """Deterministic pair hypotheses followed by inlier least squares."""
    y, values = np.asarray(y, float), np.asarray(values, float)
    if len(y) < 2 or np.ptp(y) == 0:
        return None
    ids = np.unique(np.linspace(0, len(y) - 1, min(24, len(y))).astype(int))
    # Evaluate all deterministic hypotheses in one NumPy batch. Recovery fits
    # many local windows and must still collect three frames inside two seconds.
    ii,jj=np.meshgrid(ids,ids,indexing='ij')
    ii,jj=ii.ravel(),jj.ravel()
    keep=y[jj]-y[ii]>=np.ptp(y)*.3
    ii,jj=ii[keep],jj[keep]
    if not len(ii):
        return None
    slopes=(values[jj]-values[ii])/(y[jj]-y[ii])
    offsets=values[ii]-slopes*y[ii]
    residuals=np.abs(values[None,:]-(slopes[:,None]*y[None,:]+offsets[:,None]))
    counts=(residuals<=tolerance).sum(axis=1)
    candidates=np.flatnonzero(counts==counts.max())
    best=candidates[np.argmin(np.median(residuals[candidates],axis=1))]
    inside=residuals[best]<=tolerance
    if inside.sum()<2:
        return None
    for _ in range(3):
        a, b = np.polyfit(y[inside], values[inside], 1)
        updated = np.abs(values - (a * y + b)) <= tolerance
        if updated.sum() < 2:
            return None
        if np.array_equal(inside, updated):
            break
        inside = updated
    a, b = np.polyfit(y[inside], values[inside], 1)
    residual = np.abs(values - (a * y + b))
    return dict(a=float(a), b=float(b), inside=inside,
                ratio=float(inside.mean()), p95=float(np.percentile(residual[inside], 95)),
                low=float(y[inside].min()), high=float(y[inside].max()))


def _outside(fit, targets, ratio):
    span = fit['high'] - fit['low']
    return any(max(fit['low'] - y, y - fit['high'], 0) > ratio * span for y in targets)


def _shaft_center_offset(ys, centers, widths, slope, expected_width):
    """Anchor all recovery methods to measured, shaft-width cross sections."""
    core = (widths >= .75*expected_width) & (widths <= 1.35*expected_width)
    if core.sum() < 8 or np.ptp(ys[core]) < 60:
        core = np.ones(len(ys), dtype=bool)
    return float(np.median(centers[core]-slope*ys[core]))


def _depth_quality(fit, targets):
    return dict({k:v for k,v in fit.items() if k != 'inside'},
                extrapolation_px=[float(max(fit['low']-y,y-fit['high'],0)) for y in targets])


def _rgb_check(rgb, centers, fit, config):
    """RGB may veto a depth line; it never creates or moves one."""
    if rgb is None or not config['rgb_check']:
        return {'status': 'unavailable'}
    gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
    offsets = []
    for y, _, width in centers[::3]:
        y = int(y)
        x = fit['a'] * y + fit['b']
        radius = int(max(width, 12))
        lo, hi = max(0, int(x) - radius), min(gray.shape[1], int(x) + radius + 1)
        profile = gray[max(0, y-1):y+2, lo:hi].mean(axis=0)
        if len(profile) < 8:
            continue
        gradient = np.diff(cv2.GaussianBlur(profile.reshape(1, -1), (5, 1), 0)[0])
        left = np.arange(len(gradient)) + lo < x
        right = ~left
        if not left.any() or not right.any():
            continue
        li = np.flatnonzero(left)[np.argmax(np.abs(gradient[left]))]
        ri = np.flatnonzero(right)[np.argmax(np.abs(gradient[right]))]
        if (abs(gradient[li]) < 8 or abs(gradient[ri]) < 8
                or gradient[li] * gradient[ri] >= 0
                or not .5 * width <= ri - li <= 1.5 * width):
            continue
        offsets.append((lo + (li + ri + 1) / 2.) - x)
    if len(offsets) < 10:
        return {'status': 'unavailable', 'rows': len(offsets)}
    offset = float(np.median(offsets))
    return {'status': 'disagree' if abs(offset) > config['rgb_max_disagreement_px'] else 'agree',
            'rows': len(offsets), 'offset_px': offset}


def _shaft_from_edges(centers, rgb, config):
    """Recover a straight shaft from the unaffected side of a partial depth mask.

    A hook head or missing depth changes the cross-section midpoint, but need
    not change both shaft boundaries. Position and width remain depth-derived.
    RGB can refine the direction of that same boundary in a narrow corridor.
    """
    ys, mid, widths = centers.T
    # Exclude the rounded tip and bottom end; they are not straight shaft.
    core = (ys >= ys.min()+16) & (ys <= ys.max()-10)
    if core.sum() < config['min_rows']:
        return None
    ys, mid, widths = ys[core], mid[core], widths[core]
    fits = []
    for sign in (-1, 1):
        values = mid + sign*(widths-1)/2
        fit = robust_line(ys, values, config['edge_max_residual_px'])
        if (fit is not None and fit['ratio'] >= config['min_inlier_ratio']
                and fit['high']-fit['low'] >= config['short_min_span_px']
                and abs(math.degrees(math.atan(fit['a']))) <= config['max_angle_deg']):
            fits.append((fit['p95'] + (1-fit['ratio'])*5, sign, fit))
    if not fits:
        return None
    _, sign, edge = min(fits, key=lambda item: item[0])
    inside = edge['inside']
    # Wider cross sections include the hook head; narrow quartile describes shaft.
    shaft_width = float(np.percentile(widths[inside], 25))
    anchor_y = float(np.median(ys[inside]))
    slope = edge['a']
    assist = {'status': 'unavailable'}
    if rgb is not None and config['rgb_check']:
        gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY).astype(float)
        edge_points = []
        y0, y1 = config['roi'][1], config['roi'][3]
        for y in range(y0, y1, 2):
            predicted = edge['a']*y + edge['b']
            lo, hi = max(1, int(predicted)-6), min(gray.shape[1]-2, int(predicted)+7)
            if hi <= lo:
                continue
            grad = (gray[y, lo+1:hi+1]-gray[y, lo-1:hi-1])/2
            idx = int(np.argmax(np.abs(grad)))
            if abs(grad[idx]) >= 10:
                edge_points.append([y, lo+idx])
        if len(edge_points) >= 40:
            samples = np.asarray(edge_points)
            rgb_fit = robust_line(samples[:,0], samples[:,1], 1.5)
            if (rgb_fit is not None and rgb_fit['ratio'] >= .8
                    and rgb_fit['high']-rgb_fit['low'] >= 250
                    and abs(rgb_fit['a']-slope) <= config['rgb_direction_tolerance']
                    and abs(rgb_fit['a']*anchor_y+rgb_fit['b']
                            -(edge['a']*anchor_y+edge['b'])) <= 4):
                slope = rgb_fit['a']
                assist = {'status': 'direction_assist', 'slope': slope}
        tracked, paired = _track_depth_edge(gray, edge, anchor_y, sign, shaft_width, config)
        if (paired['status'] == 'tracked_direction_assist'
                and abs(tracked['a']-edge['a']) <= config['rgb_direction_tolerance']):
            slope, assist = tracked['a'], paired
    fit = dict(edge)
    fit['a'] = slope
    fit['b'] = _shaft_center_offset(ys, mid, widths, slope, shaft_width)
    fit['inside'] = np.ones(len(centers), dtype=bool)
    fit['shaft_width_px'] = shaft_width
    fit['edge_side'] = 'right' if sign == 1 else 'left'
    fit['rgb_assist'] = assist
    return fit


def _estimate_existing(depth, rgb=None, depth_scale=.001, options=None):
    """Return quality and [x_pixel, y_pixel, depth_mm] endpoints, never XYZ.

    Position, width and distance come from original valid depth pixels. RGB
    may refine a depth-supported boundary direction, never create a candidate.
    Morphology groups candidates without manufacturing measurement support.
    """
    config = validate_options(options)
    result = {'success': False, 'reason': 'no_candidate', 'quality': {}, 'endpoints': None}
    if (depth is None or depth.ndim != 2 or depth.dtype != np.uint16
            or not math.isfinite(depth_scale) or depth_scale <= 0):
        result['reason'] = 'invalid_depth'
        return result
    if rgb is not None and (rgb.ndim != 3 or rgb.shape[:2] != depth.shape or rgb.shape[2] != 3):
        result['reason'] = 'invalid_rgb_shape'
        return result
    height, width = depth.shape
    x0, y0, x1, y1 = map(int, config['roi'])
    if not (0 <= x0 < x1 <= width and 0 <= y0 < y1 < height):
        result['reason'] = 'invalid_roi'
        return result
    targets = [y0, y1]
    mm = depth.astype(np.float64) * (depth_scale * 1000.)
    valid = (mm > config['depth_min_mm']) & (mm < config['depth_max_mm'])
    mask = np.zeros(depth.shape, np.uint8)
    mask[y0:y1, x0:x1] = valid[y0:y1, x0:x1]
    grouped = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(grouped)
    candidates, rejections = [], []
    rejected_labels = []
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_HEIGHT] < 30:
            continue
        centers = []
        for y in range(y0, y1, 2):
            xs = np.flatnonzero((labels[y] == label) & (mask[y] != 0))
            if len(xs) < config['min_width_px']:
                continue
            runs = np.split(xs, np.flatnonzero(np.diff(xs) > 2) + 1)
            runs = [r for r in runs if config['min_width_px'] <= r[-1]-r[0]+1 <= config['max_width_px']]
            # Multiple cross-sections at this height are ambiguous.
            if len(runs) == 1:
                r = runs[0]
                centers.append([y, (r[0]+r[-1])/2., r[-1]-r[0]+1])
        if len(centers) < config['min_rows']:
            rejections.append('insufficient_depth_rows')
            continue
        centers = np.asarray(centers)
        fit = robust_line(centers[:, 0], centers[:, 1], config['max_residual_px'])
        if fit is None:
            rejections.append('line_fit_failed')
            continue
        short = False
        if (fit['high']-fit['low'] < config['min_span_px']
                or fit['ratio'] < config['min_inlier_ratio']):
            recovered = _shaft_from_edges(centers, rgb, config)
            if recovered is not None:
                fit, short = recovered, True
        span_limit = config['short_min_span_px'] if short else config['min_span_px']
        extrapolation = config['short_max_extrapolation_ratio'] if short else config['max_extrapolation_ratio']
        quality = {k: v for k, v in fit.items() if k != 'inside'}
        quality['method'] = 'depth_shaft_edge' if short else 'depth_midpoints'
        quality['rows'] = len(centers)
        quality['span_px'] = fit['high'] - fit['low']
        if (quality['span_px'] < span_limit
                or fit['ratio'] < config['min_inlier_ratio']
                or fit['p95'] > config['max_residual_px']
                or abs(math.degrees(math.atan(fit['a']))) > config['max_angle_deg']
                or _outside(fit, targets, extrapolation)):
            rejections.append('unreliable_depth_line')
            result['quality'] = quality
            continue
        inside = centers[fit['inside']]
        widths = inside[:, 2]
        if not short and np.percentile(np.abs(widths - np.median(widths)), 90) > .3 * np.median(widths):
            rejections.append('inconsistent_width')
            continue
        if not short:
            fit['b'] = _shaft_center_offset(inside[:,0], inside[:,1], widths, fit['a'], np.median(widths))
            quality['b'] = fit['b']
        rgb_quality = fit['rgb_assist'] if short else _rgb_check(rgb, inside, fit, config)
        quality['rgb'] = rgb_quality
        if rgb_quality['status'] == 'disagree':
            rejections.append('rgb_depth_disagreement')
            rejected_labels.append(label)
            continue
        samples = sample_shaft_depth(mm, labels == label, fit['a'], fit['b'],
            max(1,int(float(fit.get('shaft_width_px',np.median(widths)))*.3)),
            [x0,int(fit['low']),x1,min(y1,int(fit['high'])+1)],
            (config['depth_min_mm'],config['depth_max_mm']),config['depth_bin_px'],config['min_depth_samples'])
        if len(samples) < config['min_depth_bins']:
            rejections.append('insufficient_depth_bins')
            continue
        samples = np.asarray(samples)
        zfit = robust_line(samples[:, 0], samples[:, 1], config['max_depth_residual_mm'])
        if (zfit is None or zfit['ratio'] < config['min_inlier_ratio']
                or _outside(zfit, targets, extrapolation)):
            rejections.append('unreliable_depth_profile')
            continue
        quality['depth'] = _depth_quality(zfit, targets)
        quality['depth_bins'] = len(samples)
        points = [[fit['a']*y+fit['b'], float(y), zfit['a']*y+zfit['b']] for y in targets]
        if not all(0 <= x < width and config['depth_min_mm'] < z < config['depth_max_mm'] for x, _, z in points):
            rejections.append('invalid_endpoints')
            continue
        candidates.append((label, {'success': True, 'reason': 'ok', 'quality': quality, 'endpoints': points}))
    if len(candidates) == 1:
        return candidates[0][1]
    result['reason'] = 'ambiguous_candidates' if candidates else (rejections[-1] if rejections else 'no_candidate')
    result['rejections'] = rejections
    if candidates:
        result['candidate_labels'] = [label for label,_ in candidates]
    elif rejected_labels:
        result['reason'] = 'rgb_depth_disagreement'
        result['candidate_labels'] = rejected_labels
    return result


def _segment_rows(mask, labels, members, mm, config):
    rows = []
    x0, y0, x1, y1 = config['roi']
    belongs = np.isin(labels, members) & (mask != 0)
    for y in range(y0, y1, 2):
        xs = np.flatnonzero(belongs[y])
        if not len(xs):
            continue
        runs = np.split(xs, np.flatnonzero(np.diff(xs) > 2)+1)
        runs = [r for r in runs if config['min_width_px'] <= r[-1]-r[0]+1 <= config['max_width_px']]
        if len(runs) == 1:
            r = runs[0]
            rows.append([y, float(r[0]), float(r[-1]), float(np.median(mm[y,r]))])
    return np.asarray(rows, float).reshape(-1,4), belongs


def _bin_rows(rows, size):
    bins = []
    for key in np.unique((rows[:,0] // size).astype(int)):
        part = rows[(rows[:,0] // size).astype(int) == key]
        if len(part) >= 2:
            bins.append(np.median(part,axis=0))
    return np.asarray(bins,float).reshape(-1,4)


def _associate_segments(mask, labels, stats, mm, config):
    """Only associate non-overlapping components; parallel rods remain separate."""
    pieces = []
    for label in range(1,len(stats)):
        if stats[label,cv2.CC_STAT_HEIGHT] < 30:
            continue
        rows, _ = _segment_rows(mask,labels,[label],mm,config)
        if len(rows) < 10:
            continue
        bins = _bin_rows(rows,config['segment_bin_px'])
        if len(bins) < 3:
            continue
        fit = robust_line(bins[:,0],(bins[:,1]+bins[:,2])/2,config['segment_residual_px'])
        if fit is not None:
            pieces.append({'members':[label], 'rows':rows,'fit':fit})
    def compatible(a,b):
        ar,br = a['rows'],b['rows']
        # Never join simultaneous targets at the same heights.
        if min(ar[:,0].max(),br[:,0].max()) >= max(ar[:,0].min(),br[:,0].min()):
            return False
        gap = max(ar[:,0].min(),br[:,0].min())-min(ar[:,0].max(),br[:,0].max())
        af,bf = a['fit'],b['fit']
        y=(max(ar[:,0].min(),br[:,0].min())+min(ar[:,0].max(),br[:,0].max()))/2
        return (gap <= config['merge_gap_px']
                and abs(math.degrees(math.atan(af['a'])-math.atan(bf['a']))) <= config['merge_angle_deg']
                and abs(af['a']*y+af['b']-bf['a']*y-bf['b']) <= config['merge_offset_px']
                and abs(np.median(ar[:,3])-np.median(br[:,3])) <= config['merge_depth_mm'])
    # A branching association is ambiguous. Do not collapse two alternatives.
    links = {i:[] for i in range(len(pieces))}
    for i,a in enumerate(pieces):
        for j in range(i+1,len(pieces)):
            if compatible(a,pieces[j]):
                links[i].append(j)
                links[j].append(i)
    groups, seen = [],set()
    for i in range(len(pieces)):
        if i in seen:
            continue
        stack, component = [i],set()
        while stack:
            node=stack.pop()
            if node not in component:
                component.add(node)
                stack.extend(links[node])
        seen.update(component)
        ordered=sorted(component,key=lambda k:pieces[k]['rows'][0,0])
        if any(not compatible(pieces[a],pieces[b]) for a,b in zip(ordered,ordered[1:])):
            groups.extend([pieces[k]['members'] for k in ordered])
        else:
            groups.append([label for k in ordered for label in pieces[k]['members']])
    return groups


def _assist_segment_direction(rgb, fit, anchor_y, config, side=0):
    diagnostic = {'status':'unavailable'}
    if rgb is None or not config['rgb_check']:
        return fit,diagnostic
    gray=rgb if rgb.ndim==2 else cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY).astype(float)
    ys=np.arange(config['roi'][1],config['roi'][3],2)
    xs=(fit['a']*ys+fit['b']).astype(int)[:,None]+np.arange(-6,7)[None,:]
    valid=(xs>=1)&(xs<gray.shape[1]-1)
    xs=np.clip(xs,1,gray.shape[1]-2)
    grad=(gray[ys[:,None],xs+1]-gray[ys[:,None],xs-1])/2
    strength=-side*grad if side else np.abs(grad)
    strength=np.where(valid,strength,-np.inf)
    best=strength.argmax(axis=1)
    keep=strength[np.arange(len(ys)),best]>=10
    points=np.column_stack((ys[keep],xs[np.arange(len(ys)),best][keep]))
    if len(points)<40:
        return fit,diagnostic
    points=np.asarray(points)
    aided=robust_line(points[:,0],points[:,1],1.5)
    if (aided is not None and aided['ratio']>=.8 and aided['high']-aided['low']>=250
            and abs(aided['a']-fit['a'])<=config['rgb_direction_tolerance']
            and abs((aided['a']-fit['a'])*anchor_y+aided['b']-fit['b'])<=4):
        # Preserve the depth anchor; RGB contributes only a direction.
        adjusted=dict(fit,a=aided['a'],b=fit['a']*anchor_y+fit['b']-aided['a']*anchor_y)
        return adjusted,{'status':'direction_assist','slope':aided['a']}
    return fit,diagnostic


def _track_depth_edge(gray, fit, anchor_y, side, shaft_width, config):
    """Follow a depth-anchored side locally instead of extrapolating its slope.

    Confirm the opposite RGB side as well: a single highlight is not sufficient
    to rotate a depth estimate. Only direction is returned; position stays depth.
    """
    if gray is None or not config['rgb_check']:
        return fit, {'status':'unavailable'}
    y0,y1=config['roi'][1],config['roi'][3]
    anchor_y=int(np.clip(round(anchor_y),y0,y1-1))
    anchor_x=fit['a']*anchor_y+fit['b']
    tracked=[]
    for direction in (-1,1):
        last_y,last_x=anchor_y,anchor_x
        slope=fit['a']
        misses=0
        for y in range(anchor_y,y0-1 if direction<0 else y1,2*direction):
            predicted=last_x+slope*(y-last_y)
            xs=np.arange(max(1,int(predicted)-6),min(gray.shape[1]-1,int(predicted)+7))
            if not len(xs):
                break
            grad=(gray[y,xs+1]-gray[y,xs-1])/2
            strengths=-side*grad
            candidates=np.flatnonzero(strengths>=10)
            if not len(candidates):
                misses+=1
                if misses>5:
                    break
                continue
            # Local continuity discourages switching to a metal highlight.
            idx=candidates[np.argmax(strengths[candidates]-2*np.abs(xs[candidates]-predicted))]
            x=float(xs[idx])
            other=x-side*shaft_width
            ox=np.arange(max(1,int(other)-6),min(gray.shape[1]-1,int(other)+7))
            if not len(ox):
                break
            opposite=side*(gray[y,ox+1]-gray[y,ox-1])/2
            oi=int(np.argmax(opposite))
            width=abs(x-ox[oi])
            if opposite[oi]<10 or not .6*shaft_width<=width<=1.6*shaft_width:
                misses+=1
                if misses>5:
                    break
                continue
            tracked.append([y,x,float(ox[oi])])
            if y!=last_y:
                slope=.8*slope+.2*np.clip((x-last_x)/(y-last_y),-.3,.3)
            last_y,last_x=y,x
            misses=0
    if len(tracked)<60:
        return fit,{'status':'unavailable','tracked_rows':len(tracked)}
    points=np.unique(np.asarray(tracked),axis=0)
    edge=robust_line(points[:,0],points[:,1],1.5)
    other=robust_line(points[:,0],points[:,2],1.5)
    if (edge is None or other is None or edge['ratio']<.8 or other['ratio']<.8
            or min(edge['high'],other['high'])-max(edge['low'],other['low'])+2<250
            or abs(edge['a']-other['a'])>.02
            or abs(edge['a']-fit['a'])>config['rgb_track_slope_tolerance']
            or abs((edge['a']-fit['a'])*anchor_y+edge['b']-fit['b'])>4):
        return fit,{'status':'unavailable','tracked_rows':len(points)}
    slope=(edge['a']+other['a'])/2
    adjusted=dict(fit,a=slope,b=anchor_x-slope*anchor_y)
    return adjusted,{'status':'tracked_direction_assist','slope':slope,
                     'tracked_rows':len(points),'span_px':edge['high']-edge['low'],
                     'opposite_slope':other['a']}


def _recover_segmented(depth,rgb,depth_scale,config, retry=None):
    from UpperHookDirection import depth_anchored_direction
    gray=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY).astype(float) if rgb is not None else None
    mm=depth.astype(float)*(depth_scale*1000)
    mask=np.zeros(depth.shape,np.uint8)
    x0,y0,x1,y1=config['roi']
    mask[y0:y1,x0:x1]=(mm[y0:y1,x0:x1]>config['depth_min_mm'])&(mm[y0:y1,x0:x1]<config['depth_max_mm'])
    grouped=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,3),np.uint8))
    _,labels,stats,_=cv2.connectedComponentsWithStats(grouped)
    groups=_associate_segments(mask,labels,stats,mm,config)
    if retry:
        reason, candidate_labels = retry
        if reason == 'rgb_depth_disagreement' and len(candidate_labels) == 1:
            groups = [candidate_labels]
        elif reason == 'ambiguous_candidates':
            groups = [group for group in groups if set(candidate_labels) <= set(group)]
        else:
            groups = []
    candidates,diagnostics=[],[]
    for members in groups:
        rows,belongs=_segment_rows(mask,labels,members,mm,config)
        bins=_bin_rows(rows,config['segment_bin_px'])
        coarse=robust_line(rows[:,0],(rows[:,1]+rows[:,2])/2,config['segment_residual_px']) if len(rows)>=2 else None
        # Suppress alternating boundary spikes using neighbouring measured
        # bins. Do not smooth across missing depth or fabricate gap support.
        original=bins.copy()
        for i in range(1,len(bins)-1):
            if np.max(np.diff(original[i-1:i+2,0]))<=config['segment_bin_px']*1.5:
                bins[i,1:3]=np.mean(original[i-1:i+2,1:3],axis=0)
        diag={'components':members,'rows':len(rows),'bins':len(bins),'reason':'no_stable_edge'}
        diagnostics.append(diag)
        if len(rows)<config['min_rows'] or len(bins)<config['min_depth_bins']:
            diag['reason']='insufficient_segment_support'
            continue
        edges=[]
        paired=depth_anchored_direction(gray,rows,config)
        if paired is not None:
            center,shaft_width,assist=paired
            edges.append((-200,center,shaft_width,assist,0,0))
        for column,sign in [(1,-1),(2,1)]:
            windows=[]
            for start in range(int(bins[0,0]),int(bins[-1,0])-config['segment_window_px']+2,config['segment_step_px']):
                part=bins[(bins[:,0]>=start)&(bins[:,0]<start+config['segment_window_px'])]
                if len(part)<4:
                    continue
                local=robust_line(part[:,0],part[:,column],config['segment_residual_px'])
                if (local is not None and local['ratio']>=config['min_inlier_ratio']
                        and abs(math.degrees(math.atan(local['a'])))<=config['max_angle_deg']):
                    windows.append(local)
            if len(windows)<config['segment_min_windows']:
                continue
            global_edge=robust_line(bins[:,0],bins[:,column],config['segment_residual_px'])
            for seed in ([global_edge] if global_edge is not None else [])+windows:
                seed,seed_assist=_assist_segment_direction(gray,seed,(seed['low']+seed['high'])/2,config,sign)
                supporting=[w for w in windows if abs(math.degrees(math.atan(w['a'])-math.atan(seed['a'])))<=config['merge_angle_deg']
                            and abs((w['a']-seed['a'])*((w['low']+w['high'])/2)+w['b']-seed['b'])<=config['segment_residual_px']]
                if len(supporting)<config['segment_min_windows']:
                    continue
                selected=np.zeros(len(bins),bool)
                for w in supporting:
                    selected|=(bins[:,0]>=w['low'])&(bins[:,0]<=w['high'])
                if selected.mean()<config['segment_min_coverage']:
                    continue
                part=bins[selected]
                edge=robust_line(part[:,0],part[:,column],config['segment_residual_px'])
                if edge is None:
                    continue
                anchor_y=float(np.median(part[edge['inside'],0]))
                if coarse is not None and abs(edge['a']-coarse['a'])>config['segment_direction_tolerance']:
                    # A locally chipped side must not overturn the coarse
                    # depth shaft direction. Re-anchor using measured bins.
                    edge=dict(edge,a=coarse['a'],b=float(np.median(part[:,column]-coarse['a']*part[:,0])))
                edge,assist=_assist_segment_direction(gray,edge,anchor_y,config,sign)
                tracked,tracking=_track_depth_edge(gray,edge,anchor_y,sign,
                    float(np.percentile(part[:,2]-part[:,1]+1,25)),config)
                if tracking['status']=='tracked_direction_assist':
                    edge,assist=tracked,tracking
                if (assist['status']=='unavailable' and seed_assist['status']=='direction_assist'
                        and abs(seed['a']-edge['a'])<=config['rgb_direction_tolerance']
                        and abs((seed['a']-edge['a'])*anchor_y+seed['b']-edge['b'])<=4):
                    edge=dict(edge,b=edge['a']*anchor_y+edge['b']-seed['a']*anchor_y,a=seed['a'])
                    assist=seed_assist
                residual=np.abs(bins[:,column]-(edge['a']*bins[:,0]+edge['b']))
                inside=selected&(residual<=config['segment_residual_px'])
                ratio=float(inside.sum()/selected.sum())
                if (ratio<config['min_inlier_ratio'] or inside.sum()<config['min_depth_bins']
                        or np.ptp(bins[inside,0])<config['short_min_span_px']
                        or coarse is None or abs(edge['a']-coarse['a'])>(config['rgb_track_slope_tolerance']
                            if assist['status']=='tracked_direction_assist' else config['segment_direction_tolerance'])
                        or abs(math.degrees(math.atan(edge['a'])))>config['max_angle_deg']):
                    continue
                edge.update(inside=inside,ratio=ratio,p95=float(np.percentile(residual[inside],95)),
                            low=float(bins[inside,0].min()),high=float(bins[inside,0].max()),
                            coverage=float(inside.mean()))
                widths=bins[inside,2]-bins[inside,1]+1
                shaft_width=float(np.percentile(widths,25))
                center=dict(edge,b=_shaft_center_offset(bins[inside,0],
                    (bins[inside,1]+bins[inside,2])/2,widths,edge['a'],shaft_width))
                # Prefer broad independent depth support before residual quality.
                score=(0 if assist['status'] in ('direction_assist','tracked_direction_assist') else 100)-100*edge['coverage']+edge['p95']+(1-ratio)*5
                edges.append((score,center,shaft_width,assist,sign,len(supporting)))
        if not edges:
            continue
        _,fit,shaft_width,assist,sign,window_count=min(edges,key=lambda item:item[0])
        if _outside(fit,[y0,y1],config['short_max_extrapolation_ratio']):
            diag['reason']='segment_extrapolation'
            continue
        if retry and retry[0] == 'rgb_depth_disagreement':
            check_centers = np.column_stack((rows[:,0], (rows[:,1]+rows[:,2])/2, rows[:,2]-rows[:,1]+1))
            if _rgb_check(rgb,check_centers,fit,config)['status'] != 'agree':
                diag['reason']='rgb_depth_disagreement'
                continue
        samples=sample_shaft_depth(mm,belongs,fit['a'],fit['b'],max(1,int(shaft_width*.3)),
            [x0,int(fit['low']),x1,min(y1,int(fit['high'])+1)],
            (config['depth_min_mm'],config['depth_max_mm']),config['depth_bin_px'],config['min_depth_samples'])
        if len(samples)<config['min_depth_bins']:
            diag['reason']='insufficient_depth_bins'
            continue
        samples=np.asarray(samples)
        zfit=robust_line(samples[:,0],samples[:,1],config['max_depth_residual_mm'])
        if (zfit is None or zfit['ratio']<config['min_inlier_ratio']
                or zfit['high']-zfit['low']<config['short_min_span_px']
                or _outside(zfit,[y0,y1],config['short_max_extrapolation_ratio'])):
            diag['reason']='unreliable_depth_profile'
            continue
        points=[[float(fit['a']*y+fit['b']),float(y),float(zfit['a']*y+zfit['b'])] for y in [y0,y1]]
        if not all(x0<=x<x1 and config['depth_min_mm']<z<config['depth_max_mm'] for x,y,z in points):
            diag['reason']='invalid_endpoints'
            continue
        quality={k:v for k,v in fit.items() if k!='inside'}
        quality.update(method='depth_segmented',span_px=fit['high']-fit['low'],shaft_width_px=shaft_width,
                       rgb=assist,edge_side={1:'right',-1:'left',0:'paired'}[sign],components=members,
                       windows=window_count,rows=len(rows),depth_bins=len(samples),
                       depth=_depth_quality(zfit,[y0,y1]))
        quality['rgb_tracking_used']=assist['status'] in ('tracked_direction_assist','paired_depth_direction_assist')
        diag['reason']='ok'
        candidates.append({'success':True,'reason':'ok','quality':quality,'endpoints':points})
    if len(candidates)==1:
        result=candidates[0]
    else:
        result={'success':False,'reason':'ambiguous_candidates' if candidates else 'segmented_recovery_failed',
                'quality':{},'endpoints':None}
    result['segments']=diagnostics
    return result


def estimate_upper_hook(depth,rgb=None,depth_scale=.001,options=None):
    """Preserve accepted estimates; recover failed lines from depth segments."""
    result=_estimate_existing(depth,rgb,depth_scale,options)
    if result['reason'] in ('invalid_depth','invalid_rgb_shape','invalid_roi'):
        return result
    config=validate_options(options)
    from UpperHookSparse import recover_sparse, lamp_evidence
    if result['reason'] in ('rgb_depth_disagreement','ambiguous_candidates'):
        recovered = _recover_segmented(depth,rgb,depth_scale,config,
                                       (result['reason'],result['candidate_labels']))
        if recovered['success'] and lamp_evidence(depth,rgb,depth_scale,config,recovered) is None:
            recovered['initial_failure'] = result['reason']
            return recovered
        result['segments'] = recovered['segments']
        return result
    if result['success']:
        evidence=lamp_evidence(depth,rgb,depth_scale,config,result)
        if evidence is None:
            return result
        recovered=result
    else:
        recovered=_recover_segmented(depth,rgb,depth_scale,config)
        evidence=lamp_evidence(depth,rgb,depth_scale,config,recovered)
    recovered['initial_failure']=result['reason']
    if not recovered['success'] or evidence is not None:
        sparse=recover_sparse(depth,rgb,depth_scale,config)
        sparse['previous_failure']=recovered['reason']
        sparse['segments']=recovered.get('segments',[])
        if evidence is not None:
            sparse['quality']['lamp_evidence']=evidence
            if not sparse['success']:
                sparse['reason']='lamp_interference'
        return sparse
    return recovered


def select_consistent(results, options=None, minimum=3):
    """Select one complete observed line from a majority cluster, no axis mixing."""
    config = validate_options(options)
    if len(results) < minimum:
        return None
    points = np.asarray([r['endpoints'] for r in results], dtype=float)
    distances = np.abs(points[:, None] - points[None, :])
    near = ((distances[:, :, :, :2].max(axis=(2, 3)) <= config['consensus_px'])
            & (distances[:, :, :, 2].max(axis=2) <= config['consensus_mm']))
    best = int(np.argmax(near.sum(axis=1)))
    if near[best].sum() < minimum or near[best].sum() <= len(results)/2:
        return None
    cluster = np.flatnonzero(near[best])
    center = np.median(points[cluster], axis=0)
    error = (np.abs(points[cluster, :, :2]-center[:, :2]).sum(axis=(1, 2)) / config['consensus_px']
             + np.abs(points[cluster, :, 2]-center[:, 2]).sum(axis=1) / config['consensus_mm'])
    return int(cluster[np.argmin(error)])
