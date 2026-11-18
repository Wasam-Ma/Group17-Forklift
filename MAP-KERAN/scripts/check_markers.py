#!/usr/bin/env python3
"""Decode the marker patterns extracted from each generated SDF's visuals.

This orthographic pattern check is separate from actual camera-range acceptance.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def raster(link, center, length):
    size=600;scale=400/length
    im=np.full((size,size),255,np.uint8)
    faces=[]
    for visual in link.findall('visual'):
        if 'marker_' not in visual.get('name',''):continue
        p=list(map(float,visual.findtext('pose').split()))
        shape=list(map(float,visual.findtext('geometry/box/size').split()))
        color=list(map(float,visual.findtext('material/diffuse').split()))
        faces.append((p,shape,int(round(color[0]*255))))
    for p,shape,color in sorted(faces,key=lambda value:value[0][0],reverse=True):
        x0=round(size/2-(p[1]-center[1]+shape[1]/2)*scale)
        x1=round(size/2-(p[1]-center[1]-shape[1]/2)*scale)
        y0=round(size/2-(p[2]-center[2]+shape[2]/2)*scale)
        y1=round(size/2-(p[2]-center[2]-shape[2]/2)*scale)
        cv2.rectangle(im,(x0,y0),(x1,y1),color,-1)
    return im


def main():
    suite=json.loads((ROOT/'acceptance_suite.json').read_text());records=[]
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for scene in suite['scenes']:
        world=ET.parse(ROOT/'worlds'/(scene['id']+'.sdf')).getroot().find('world')
        for label,path,center,length,expected in [
            ('pickup',"model[@name='pallet']/link",[-.302,0.,.07],.10,17),
            ('B',"model[@name='B_wall_marker_23']/link",[4.998,3.,.80],.30,23)]:
            image=raster(world.find(path),center,length)
            corners,ids,_=cv2.aruco.detectMarkers(image,dictionary)
            values=ids.flatten().tolist() if ids is not None else []
            assert values==[expected],f'{scene["id"]} {label}: decoded {values}'
            records.append({'scene':scene['id'],'marker':label,'expected_id':expected,'decoded_ids':values,'passed':True})
            if scene['id']=='01_open':cv2.imwrite(str(ROOT/'previews'/(label+'_marker_pattern.png')),image)
    (ROOT/'validation/marker_patterns.json').write_text(json.dumps({
        'all_passed':True,'opencv_version':cv2.__version__,'scope':'SDF visual pattern only; not camera detection at docking range',
        'checks':records},indent=2)+'\n')
    print('All 6 SDF marker patterns decode to the declared IDs.')


if __name__=='__main__':main()
