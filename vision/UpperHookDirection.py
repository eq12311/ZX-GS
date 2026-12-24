"""Paired RGB direction support, consumed only after a measured shaft exists."""
import math
import cv2
import numpy as np


def depth_anchored_direction(gray, rows, config):
    from UpperHook import robust_line
    if gray is None or not config['rgb_check'] or len(rows)<config['min_rows']:
        return None
    y0,y1=int(rows[:,0].min()),int(rows[:,0].max())+1
    if y1-y0<config['short_min_span_px']:
        return None
    centers=(rows[:,1]+rows[:,2])/2
    width=float(np.median(rows[:,2]-rows[:,1]+1))
    # A median height can lie inside a large depth hole between fragments.
    anchor_y=float(rows[np.argmin(np.abs(rows[:,0]-np.median(rows[:,0]))),0])
    anchor_x=float(np.median(centers[np.abs(rows[:,0]-anchor_y)<20]))
    radius=max(15,int(width))
    lo=max(config['roi'][0],int(rows[:,1].min())-radius)
    hi=min(config['roi'][2],int(rows[:,2].max())+radius)
    # Follow visible shaft beyond its sparse depth patch, while retaining
    # the original measured anchor and requiring two independent RGB sides.
    ry0,ry1=config['roi'][1],config['roi'][3]
    crop=gray[ry0:ry1,lo:hi].astype(np.uint8)
    lines=cv2.HoughLinesP(cv2.Canny(crop,20,50),1,np.pi/720,25,
                          minLineLength=60,maxLineGap=15)
    if lines is None:
        return None
    proposals=[]
    for x,y,xx,yy in lines[:,0]:
        if abs(yy-y)<60:
            continue
        a=(xx-x)/(yy-y)
        b=x+lo-a*(y+ry0)
        if (abs(math.degrees(math.atan(a)))>config['max_angle_deg']
                or abs(a*anchor_y+b-anchor_x)>width):
            continue
        if not any(abs(a-aa)<.015 and abs((a-aa)*anchor_y+b-bb)<3 for aa,bb in proposals):
            proposals.append((a,b))
    axes=[]
    for i,(a,b) in enumerate(proposals):
        for aa,bb in proposals[i+1:]:
            if abs(a-aa)>.04:
                continue
            left,right=sorted([(a,b),(aa,bb)],key=lambda l:l[0]*anchor_y+l[1])
            pair_width=(right[0]-left[0])*anchor_y+right[1]-left[1]
            if not max(config['min_width_px'],width*.6)<=pair_width<=min(60,width*1.4):
                continue
            measured=[]
            for y in range(ry0,ry1,2):
                pairs=[]
                for polarity in (-1,1):
                    found=[]
                    for side,(slope,offset) in [(-1,left),(1,right)]:
                        x=slope*y+offset
                        xs=np.arange(max(lo+1,int(x)-4),min(hi-1,int(x)+5))
                        if not len(xs):break
                        strength=-side*polarity*(gray[y,xs+1]-gray[y,xs-1])/2
                        best=int(np.argmax(strength))
                        if strength[best]<4:break
                        found.append(float(xs[best]))
                    if len(found)==2 and .7*pair_width<=found[1]-found[0]<=1.3*pair_width:
                        pairs.append(found)
                if pairs:
                    found=min(pairs,key=lambda p:abs((p[0]+p[1])/2-((a+aa)*y+b+bb)/2))
                    measured.append([y,*found])
            if len(measured)<40:continue
            points=np.asarray(measured)
            lf=robust_line(points[:,0],points[:,1],1.5)
            rf=robust_line(points[:,0],points[:,2],1.5)
            if (lf is None or rf is None or min(lf['ratio'],rf['ratio'])<.8
                    or min(lf['high'],rf['high'])-max(lf['low'],rf['low'])<120
                    or abs(lf['a']-rf['a'])>.02):
                continue
            slope=(lf['a']+rf['a'])/2
            rgb_b=(lf['b']+rf['b'])/2
            if abs(math.degrees(math.atan(slope)))>config['max_angle_deg']:
                continue
            # RGB never supplies transverse position or distance. The depth
            # center must agree locally and must span independent heights.
            offset=centers-(slope*rows[:,0]+rgb_b)
            if abs(np.median(offset))>4:continue
            depth_b=float(np.median(centers-slope*rows[:,0]))
            residual=np.abs(centers-slope*rows[:,0]-depth_b)
            # Depth holes chip the two sides unequally. Confirm that the
            # paired direction stays within the measured shaft, rather than
            # demanding its noisy transverse midpoints form a straight edge.
            half_width=np.minimum(rows[:,2]-rows[:,1]+1,width)*.5
            inside=residual<=np.maximum(config['segment_residual_px'],half_width)
            if inside.mean()<config['min_inlier_ratio'] or np.ptp(rows[inside,0])<config['short_min_span_px']:
                continue
            axis={'a':slope,'b':depth_b,'inside':inside,'ratio':float(inside.mean()),
                  'p95':float(np.percentile(residual[inside],95)),
                  'low':float(rows[inside,0].min()),'high':float(rows[inside,0].max()),
                  'coverage':float(inside.mean())}
            if not any(abs((slope-r['a'])*anchor_y+depth_b-r['b'])<3 and abs(slope-r['a'])<.015 for r in axes):
                axes.append(axis)
    if len(axes)!=1:return None
    return axes[0],width,{'status':'paired_depth_direction_assist',
                         'slope':axes[0]['a']}
