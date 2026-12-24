"""Sparse measured-depth recovery and task-local accumulation; no camera/ROS IO."""
import math

import cv2
import numpy as np


def _paired_axes(rgb, config):
    """RGB proposals are only consumed after a measured depth seed exists."""
    from UpperHook import robust_line
    gray=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY).astype(float)
    x0,y0,x1,y1=config['roi']
    edges=cv2.Canny(gray[y0:y1,x0:x1].astype(np.uint8),40,100)
    lines=cv2.HoughLinesP(edges,1,np.pi/720,40,minLineLength=180,maxLineGap=25)
    if lines is None:
        return []
    proposals=[]
    for x,y,xx,yy in lines[:,0]:
        if abs(yy-y)<180:
            continue
        a=(xx-x)/(yy-y)
        if abs(math.degrees(math.atan(a)))>config['max_angle_deg']:
            continue
        b=x+x0-a*(y+y0)
        if any(abs(a-r[0])<.015 and abs((a-r[0])*500+b-r[1])<3 for r in proposals):
            continue
        proposals.append((a,b))
    axes=[]
    for i,(a,b) in enumerate(proposals):
        for aa,bb in proposals[i+1:]:
            if abs(a-aa)>.02:
                continue
            mid_y=(y0+y1)/2
            left,right=sorted([(a,b),(aa,bb)],key=lambda line:line[0]*mid_y+line[1])
            width=(right[0]-left[0])*mid_y+right[1]-left[1]
            if not config['min_width_px']<=width<=min(config['max_width_px'],60):
                continue
            measured=[]
            for y in range(y0,y1,2):
                pairs=[]
                # Metal may be brighter OR darker than the background.
                # Both sides must have opposite edge polarity at each row.
                for polarity in (-1,1):
                    found=[]
                    for side,(slope,offset) in [(-1,left),(1,right)]:
                        predicted=slope*y+offset
                        xs=np.arange(max(x0+1,int(predicted)-3),min(x1-1,int(predicted)+4))
                        if not len(xs):
                            break
                        strength=-side*polarity*(gray[y,xs+1]-gray[y,xs-1])/2
                        best=int(np.argmax(strength))
                        if strength[best]<8:
                            break
                        found.append((float(xs[best]),float(strength[best])))
                    if len(found)==2 and .7*width<=found[1][0]-found[0][0]<=1.3*width:
                        pairs.append(found)
                if pairs:
                    found=max(pairs,key=lambda pair:pair[0][1]+pair[1][1])
                    measured.append([y,found[0][0],found[1][0]])
            if len(measured)<60:
                continue
            points=np.asarray(measured)
            lf=robust_line(points[:,0],points[:,1],1.5)
            rf=robust_line(points[:,0],points[:,2],1.5)
            if (lf is None or rf is None or min(lf['ratio'],rf['ratio'])<.8
                    or min(lf['high'],rf['high'])-max(lf['low'],rf['low'])+2<250
                    or abs(lf['a']-rf['a'])>.02):
                continue
            axis={'a':(lf['a']+rf['a'])/2,'b':(lf['b']+rf['b'])/2,
                  'width':float(np.median(points[:,2]-points[:,1]+1)),
                  'rgb_span_px':float(np.ptp(points[:,0]))}
            if not any(abs(axis['a']-r['a'])<.02 and abs((axis['a']-r['a'])*mid_y+axis['b']-r['b'])<5 for r in axes):
                axes.append(axis)
    return axes


def lamp_evidence(depth, rgb, scale, config, estimate=None):
    """Explicit geometric/brightness evidence, not a generic failure label."""
    if rgb is None:
        return None
    mm=depth.astype(float)*scale*1000
    x0,y0,x1,y1=config['roi']
    mask=np.zeros(depth.shape,np.uint8)
    mask[y0:y1,x0:x1]=(mm[y0:y1,x0:x1]>config['depth_min_mm'])&(mm[y0:y1,x0:x1]<config['depth_max_mm'])
    _,labels,stats,_=cv2.connectedComponentsWithStats(cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,3),np.uint8)))
    bright=cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY)>245
    shaft_labels=set()
    if estimate is not None and estimate.get('success'):
        a,b=estimate['quality']['a'],estimate['quality']['b']
        ys=np.arange(y0,y1)
        xs=np.rint(a*ys+b).astype(int)
        inside=(xs>=x0)&(xs<x1)
        shaft_labels=set(np.unique(labels[ys[inside],xs[inside]]))-{0}
    for label in range(1,len(stats)):
        if label in shaft_labels or stats[label,4]<2000:
            continue
        ys,xs=np.nonzero(labels==label)
        points=np.column_stack((xs,ys)).astype(np.float32)
        short_side=float(min(cv2.minAreaRect(points)[1]))
        if short_side<=config['max_width_px']:
            continue
        saturated=int(((labels==label)&bright).sum())
        if saturated<100:
            continue
        return {'component_width_px':short_side,'component_pixels':int(stats[label,4]),
                'saturated_pixels':saturated}
    return None


def _finish(observation, config):
    from UpperHook import robust_line, _outside
    samples=np.asarray(observation['samples'],float)
    # One statistic per physical height band, never duplicate samples to
    # pretend repeated observations span a larger section of the shaft.
    grouped=[]
    keys=(samples[:,0]//config['depth_bin_px']).astype(int)
    for key in np.unique(keys):
        grouped.append(np.median(samples[keys==key],axis=0))
    bands=np.asarray(grouped)
    quality=dict(observation['quality'])
    quality.update(method='depth_sparse',depth_bands=len(bands),
                   measured_span_px=float(np.ptp(bands[:,0])),
                   a=observation['a'],b=observation['b'])
    failure={'success':False,'reason':'insufficient_measured_depth','quality':quality,
             'endpoints':None,'observation':observation}
    if len(bands)<config['sparse_min_bands'] or np.ptp(bands[:,0])<config['sparse_min_span_px']:
        return failure
    fit=robust_line(bands[:,0],bands[:,1],config['max_depth_residual_mm'])
    if (fit is None or fit['ratio']<config['min_inlier_ratio']
            or _outside(fit,config['roi'][1::2],config['short_max_extrapolation_ratio'])):
        quality['depth_profile_rejection']='fit_residual' if fit is None or fit['ratio']<config['min_inlier_ratio'] else 'extrapolation'
        return failure
    points=[[observation['a']*y+observation['b'],float(y),fit['a']*y+fit['b']]
            for y in config['roi'][1::2]]
    if not all(config['roi'][0]<=x<config['roi'][2] and config['depth_min_mm']<z<config['depth_max_mm'] for x,y,z in points):
        return failure
    quality['depth']={k:v for k,v in fit.items() if k!='inside'}
    return {'success':True,'reason':'ok','quality':quality,'endpoints':points,'observation':observation}


def recover_sparse(depth, rgb, scale, config):
    mm=depth.astype(float)*scale*1000
    valid=(mm>config['depth_min_mm'])&(mm<config['depth_max_mm'])
    x0,y0,x1,y1=config['roi']
    mask=np.zeros(depth.shape,np.uint8)
    mask[y0:y1,x0:x1]=valid[y0:y1,x0:x1]
    failure={'success':False,'reason':'insufficient_measured_depth','quality':{},'endpoints':None}
    ys,xs=np.nonzero(mask)
    failure['quality']['near_depth_pixels']=len(xs)
    if len(xs):
        failure['quality']['near_depth_percentiles_mm']=np.percentile(mm[ys,xs],[10,50,90]).tolist()
    failure['quality']['roi']=list(config['roi'])
    if len(xs)<config['sparse_min_pixels'] or rgb is None or not config['rgb_check']:
        return failure
    # Require measured multi-height support before considering RGB proposals.
    if len(np.unique(ys//config['depth_bin_px']))<config['sparse_min_bands']:
        return failure
    axes=_paired_axes(rgb,config)
    observations=[]
    for axis in axes:
        center=axis['a']*ys+axis['b']
        inside=np.abs(xs-center)<=axis['width']*.3
        sy,sx=ys[inside],xs[inside]
        if len(sx)<config['sparse_min_pixels']:
            continue
        keys=sy//config['depth_bin_px']
        samples=[]
        for key in np.unique(keys):
            select=keys==key
            if select.sum()>=config['min_depth_samples']:
                samples.append([float(np.median(sy[select])),float(np.median(mm[sy[select],sx[select]]))])
        if len(samples)<config['sparse_min_bands']:
            continue
        # RGB defines the sampling corridor, not the transverse position.
        # Use raw depth cross sections close to the confirmed shaft to anchor.
        offsets=[]
        measured_widths=[]
        for y in np.unique(sy):
            predicted=axis['a']*y+axis['b']
            near=np.flatnonzero(mask[y] & (np.abs(np.arange(depth.shape[1])-predicted)<=axis['width']*.7))
            if len(near)>=5 and axis['width']*.6<=np.ptp(near)+1<axis['width']*1.4:
                offsets.append((near[0]+near[-1])/2-predicted)
                measured_widths.append(float(np.ptp(near)+1))
        if len(offsets)<10:
            continue
        offset=float(np.median(offsets))
        if abs(offset)>4:
            continue
        observations.append({'a':axis['a'],'b':axis['b']+offset,'samples':samples,
                             'quality':{'rgb':{'status':'sparse_direction_assist','span_px':axis['rgb_span_px']},
                                        'depth_anchor_offset_px':offset,'shaft_width_px':float(np.median(measured_widths)),
                                        'rgb_corridor_width_px':axis['width'],
                                        'measured_pixels':len(sx),'roi':list(config['roi'])}})
    if len(observations)>1:
        return dict(failure,reason='ambiguous_candidates')
    if observations:
        return _finish(observations[0],config)
    # Detect near-depth cropped by the right boundary without claiming a
    # target identity from unrelated pixels outside the ROI.
    outside=valid[y0:y1,x1:min(depth.shape[1],x1+100)].sum()
    failure['quality']['near_depth_pixels_right_of_roi']=int(outside)
    if outside>max(100,len(xs)*2):
        failure['reason']='target_outside_roi'
    return failure


class DepthAccumulator:
    """Task-local evidence. Caller supplies a unique aligned frame identity."""
    def __init__(self, options=None):
        from UpperHook import validate_options
        self.config=validate_options(options)
        self.reset()

    def reset(self):
        self.observations=[]
        self.keys=set()
        self.frame_keys=[]
        self.last=None

    def update(self, result, key):
        if key in self.keys:
            return result
        observation=result.get('observation')
        if observation is None:
            self.reset()
            return result
        if self.last is not None:
            center_delta=abs((observation['a']-self.last['a'])*500+observation['b']-self.last['b'])
            depth_delta=abs(np.median(np.asarray(observation['samples'])[:,1])-
                            np.median(np.asarray(self.last['samples'])[:,1]))
            if center_delta>3 or abs(observation['a']-self.last['a'])>.02 or depth_delta>self.config['consensus_mm']:
                self.reset()
        self.keys.add(key)
        self.frame_keys.append(list(key) if isinstance(key,tuple) else key)
        self.observations.append(observation)
        self.last=observation
        merged=dict(observation,samples=[sample for item in self.observations for sample in item['samples']])
        combined=_finish(merged,self.config)
        combined['quality']['contributing_frames']=len(self.observations)
        combined['quality']['contributing_frame_keys']=list(self.frame_keys)
        combined['quality']['current_frame_measured_bands']=len(observation['samples'])
        # Preserve per-frame diagnostics while recording that only real,
        # matched measured depth was pooled.
        for name in ('sequence','frame_number','timestamp_ms'):
            if name in result:
                combined[name]=result[name]
        return combined
