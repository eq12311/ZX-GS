"""Measured-depth hook geometry without ROS or camera dependencies."""
import cv2
import numpy as np


def sample_shaft_depth(depth, measured, slope, intercept, half_width, bounds,
                       depth_range, bin_size=10, min_samples=5):
    """Give each measured row and each height band equal weight."""
    x0, y0, x1, y1 = bounds
    samples = []
    for start in range(y0 // bin_size * bin_size, y1, bin_size):
        rows, count = [], 0
        for y in range(max(y0, start), min(y1, start+bin_size)):
            x = int(slope*y+intercept)
            lo, hi = max(x0, x-half_width), min(x1, x+half_width+1)
            if lo >= hi:
                continue
            values = depth[y, lo:hi]
            keep = measured[y, lo:hi] & (values > depth_range[0]) & (values < depth_range[1])
            if keep.any():
                rows.append((y, np.median(values[keep])))
                count += int(keep.sum())
        if len(rows) >= 2 and count >= min_samples:
            samples.append(np.median(rows, axis=0))
    return np.asarray(samples).reshape(-1, 2)


def fit_lower_hook_depth(depth, preclose_mask, contour_mask, slope, intercept, width, roi):
    from UpperHook import robust_line, _outside

    samples = sample_shaft_depth(depth, (preclose_mask != 0) & (contour_mask != 0),
                                 slope, intercept, max(2, int(width*.3)), roi, (250,400))
    if len(samples) < 8:
        return None, 'insufficient_depth_bands'
    fit = robust_line(samples[:,0], samples[:,1], 3.)
    if fit is None or fit['ratio'] < .8 or fit['high']-fit['low'] < 80:
        return None, 'unreliable_depth_profile'
    if _outside(fit, roi[1::2], 1.5):
        return None, 'depth_extrapolation'
    points = []
    for y in roi[1::2]:
        points.append([int(round(slope*y+intercept)), y,
                       int(round(fit['a']*y+fit['b']))])
    if any(not 0 <= x < depth.shape[1] or z <= 0 for x,y,z in points):
        return None, 'invalid_endpoints'
    return (points, fit['low'], fit['high']), 'ok'


def select_lower_hook_contour(mask, min_span=80, min_width=10, max_width=95):
    """Select a shaft from the filled mask, including shafts clipped by ROI."""
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    candidates=[]
    for contour in contours:
        _,_,width,height=cv2.boundingRect(contour)
        short,long=sorted(cv2.minAreaRect(contour)[1])
        if (height<min_span or short<min_width or short>max_width
                or long<2*short or cv2.contourArea(contour)<min_span*min_width*.5):
            continue
        # Confirm multiple shaft cross sections; isolated blobs and broad
        # foreground objects must not win merely by having greater area.
        points=contour[:,0]
        rows=[]
        for y in np.unique(points[:,1]):
            xs=points[points[:,1]==y,0]
            if len(xs)>=2 and min_width<=np.ptp(xs)<=max_width:
                rows.append(y)
        if len(rows)<25 or np.ptp(rows)<min_span:
            continue
        candidates.append((height,cv2.contourArea(contour),contour))
    if not candidates:
        return None
    candidates.sort(key=lambda item:(item[0],item[1]),reverse=True)
    # Two independent, similarly long rods cannot be disambiguated by area.
    if len(candidates)>1 and candidates[1][0]>=.8*candidates[0][0]:
        return None
    return candidates[0][2]


def lower_hook_axis(depth, measured_mask, closed_mask, roi=(200,300,600,700), rgb=None,
                    diagnostic=None):
    """Separate depth surfaces, associate fragments, then validate candidates."""
    from UpperHook import DEFAULTS, _associate_segments

    quality = diagnostic if diagnostic is not None else {}
    quality.update(candidates=[], method='depth_candidates')
    measured = ((measured_mask != 0) & (depth > 250) & (depth < 400))
    split = measured.copy()
    mm = depth.astype(float)
    # Cut touching surfaces before morphology can join their silhouettes.
    split[:,1:] &= ~(measured[:,1:] & measured[:,:-1] &
                     (np.abs(mm[:,1:]-mm[:,:-1]) > 6.))
    split[1:,:] &= ~(measured[1:,:] & measured[:-1,:] &
                     (np.abs(mm[1:,:]-mm[:-1,:]) > 6.))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(split.astype(np.uint8), 8)
    config = dict(DEFAULTS, roi=list(roi), merge_gap_px=120.)
    groups = _associate_segments(split, labels, stats, depth, config)
    # Retain individual components too: association must not hide a better
    # depth-supported candidate when another fragment is contaminated.
    seeds = groups + [[i] for i in range(1,len(stats))
                      if stats[i,cv2.CC_STAT_HEIGHT] >= 80]
    seen, valid = set(), []
    for members in seeds:
        key = tuple(sorted(members))
        if key in seen:
            continue
        seen.add(key)
        member_mask = np.isin(labels, members).astype(np.uint8)
        contours,_ = cv2.findContours(member_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not contours:
            continue
        contour = cv2.convexHull(np.concatenate(contours))
        x,y,w,h = cv2.boundingRect(contour)
        short,long = sorted(cv2.minAreaRect(contour)[1])
        item = dict(members=list(key), bbox=[x,y,w,h], width=float(short))
        if h < 80 or not 10 <= short <= 95 or long < 2*short:
            item['reason'] = 'shaft_shape'
            quality['candidates'].append(item)
            continue
        axis, reason = _fit_lower_hook_candidate(
            depth, measured_mask, contour, roi, rgb)
        item['reason'] = reason
        quality['candidates'].append(item)
        if axis is None:
            continue
        # Group and single-fragment seeds may describe the same measured rod.
        if any(np.max(np.abs(np.asarray(axis['points'])-np.asarray(a['points'])),
                      axis=0)[[0,2]].max() <= 5 for a in valid):
            continue
        valid.append(axis)
    quality['valid_candidates'] = len(valid)
    if not valid:
        return None, 'no_valid_shaft' if seeds else 'no_depth_segments'
    valid.sort(key=lambda a:a['depth_high']-a['depth_low'], reverse=True)
    if len(valid) > 1:
        first,second = valid[:2]
        if second['depth_high']-second['depth_low'] >= .8*(first['depth_high']-first['depth_low']):
            return None, 'ambiguous_valid_shafts'
    return valid[0], 'ok'


def _fit_lower_hook_candidate(depth, measured_mask, contour, roi, rgb):
    """Associate measured shaft fragments by depth before estimating direction."""
    from UpperHook import robust_line, DEFAULTS, _segment_rows, _bin_rows
    from UpperHookDirection import depth_anchored_direction

    selected = np.zeros(depth.shape, np.uint8)
    cv2.drawContours(selected, [contour], 0, 1, cv2.FILLED)
    config = dict(DEFAULTS, roi=list(roi))
    measured = (measured_mask != 0) & (depth > 250) & (depth < 400)
    # Preserve distinct depth surfaces even when their pixels touch. A median
    # across two surfaces can invent a distance belonging to neither object.
    rows = []
    for yy in range(roi[1],roi[3],2):
        xs = np.flatnonzero(measured[yy] & (selected[yy] != 0))
        if len(xs) == 0:
            continue
        zs = depth[yy,xs].astype(float)
        splits = np.flatnonzero((np.diff(xs)>2) | (np.abs(np.diff(zs))>6.))+1
        for run in np.split(xs,splits):
            if 10 <= run[-1]-run[0]+1 <= 95:
                rows.append([yy,run[0],run[-1],np.median(depth[yy,run])])
    rows = np.asarray(rows,float).reshape(-1,4)
    if len(rows) < 25:
        return None, 'insufficient_shaft_rows'
    zfit = robust_line(rows[:,0], rows[:,3], 3.)
    # The seed may contain another surface. Final depth validation below
    # still requires 80% agreement after selecting the dominant layer.
    if zfit is None or zfit['ratio'] < .6 or zfit['high']-zfit['low'] < 80:
        return None, 'unreliable_depth_profile'
    bins = _bin_rows(rows[zfit['inside']],10)
    zfit = robust_line(bins[:,0],bins[:,3],3.)
    if zfit is None or zfit['ratio'] < .8 or zfit['high']-zfit['low'] < 80:
        return None, 'unreliable_depth_profile'

    # Closing can connect a foreground shaft to a different depth surface.
    # Admit fragments only within the seed's lateral envelope and depth layer.
    x,y,w,h = cv2.boundingRect(contour)
    x0,y0,x1,y1 = roi
    corridor = np.zeros(depth.shape, bool)
    corridor[y0:y1,max(x0,x-5):min(x1,x+w+5)] = True
    predicted = zfit['a']*np.arange(depth.shape[0])[:,None]+zfit['b']
    support = measured & corridor & (np.abs(depth.astype(float)-predicted) <= 5.)
    rows, _ = _segment_rows(support, support.astype(np.uint8), [1], depth, config)
    if len(rows) < 25:
        return None, 'insufficient_shaft_rows'
    bins = _bin_rows(rows, 10)
    width = float(np.median(rows[:,2]-rows[:,1]+1))
    axis = robust_line(bins[:,0], (bins[:,1]+bins[:,2])/2, max(3., width*.2))
    if axis is None:
        return None, 'unreliable_shaft_axis'
    direction = 'depth'
    if rgb is not None:
        gray = rgb.astype(float) if rgb.ndim == 2 else cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY).astype(float)
        aided = depth_anchored_direction(gray, rows, config)
        if aided is None:
            widths = rows[:,2]-rows[:,1]+1
            core = rows[widths >= .75*np.percentile(widths,90)]
            aided = depth_anchored_direction(gray, core, config)
        if aided is not None:
            axis, width, diagnostic = aided
            direction = diagnostic['status']
    if axis['ratio'] < .8 or axis['high']-axis['low'] < 80:
        return None, 'unreliable_shaft_axis'
    slope, intercept = axis['a'], axis['b']
    # Keep only measured cross sections belonging to this axis. No synthetic
    # pixels from morphology participate in either the XY or Z fit.
    centers = (rows[:,1]+rows[:,2])/2
    inside = np.abs(centers-slope*rows[:,0]-intercept) <= np.maximum(3., width*.5)
    accepted = np.zeros(depth.shape, np.uint8)
    for yy,left,right,_ in rows[inside]:
        yy,left,right = int(yy),int(left),int(right)
        accepted[yy,left:right+1] = support[yy,left:right+1]
    fitted, reason = fit_lower_hook_depth(depth, measured_mask, accepted,
                                          slope, intercept, width, list(roi))
    if fitted is None:
        return None, reason
    points, low, high = fitted
    return {'points': points, 'contour': contour, 'slope': slope,
            'intercept': intercept, 'width': width, 'depth_low': low,
            'depth_high': high, 'support_mask': accepted,
            'direction': direction}, 'ok'
