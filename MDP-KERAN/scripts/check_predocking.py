#!/usr/bin/env python3
"""Inspect downloaded maps and candidate poses; never command the forklift."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/mdp_keran'))
from mdp_keran.predocking import review_candidates
from audit_saved_maps import load_map


def main():
    root=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser()
    parser.add_argument('--profile',type=Path,default=root/'src/mdp_keran/config/predocking_candidates.json')
    parser.add_argument('--map',type=Path)
    parser.add_argument('--start',nargs=2,type=float,metavar=('X','Y'))
    parser.add_argument('--output',type=Path,default=root/'evidence/predocking_candidates')
    args=parser.parse_args()
    profile=json.loads(args.profile.read_text())
    path=args.map or root/profile['map_file']
    source=load_map(path)
    report=review_candidates(profile,source,args.start)
    report.update(map_file=str(path),source_commit=profile['source_commit'])
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'review.json').write_text(json.dumps(report,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle,Rectangle
    import numpy as np
    from matplotlib.transforms import Affine2D
    fig,axes=plt.subplots(1,2,figsize=(12,5))
    image=np.array([[0 if v==-1 else 2 if v>=65 else 1 for v in row] for row in source.rows])
    transform=Affine2D().rotate(source.origin_yaw).translate(*source.origin)
    axes[0].imshow(image,origin='lower',extent=(0,source.width*source.resolution,0,source.height*source.resolution),
                   transform=transform+axes[0].transData,cmap=ListedColormap(['#aaaaaa','white','#111111']),vmin=0,vmax=2)
    corners=[transform.transform(p) for p in [(0,0),(source.width*source.resolution,0),(0,source.height*source.resolution),(source.width*source.resolution,source.height*source.resolution)]]
    axes[0].set_xlim(min(p[0] for p in corners),max(p[0] for p in corners))
    axes[0].set_ylim(min(p[1] for p in corners),max(p[1] for p in corners))
    axes[0].set_title('Downloaded SLAM map: gray unknown / white free')
    model=profile['model_assumptions'];px,py,heading=model['pallet_pose'];length,width=model['pallet_size_xy_m']
    for index,ax in enumerate(axes):
        if index==0 and profile['frame_id']=='world':
            ax.set_xlabel('map x (m)');ax.set_ylabel('map y (m)');ax.set_aspect('equal')
            ax.set_title('World candidates withheld: current map registration required')
            continue
        rect=Rectangle((-length/2,-width/2),length,width,facecolor='#b28c5c',alpha=.6,
                       transform=Affine2D().rotate(heading).translate(px,py)+ax.transData,label='Assumed pallet')
        ax.add_patch(rect)
        for result,color in zip(report['candidates'],['#2478bd','#a13bba']):
            x,y,theta=result['pose'];tip=model['fork_tip_from_base_m']
            ax.scatter([x],[y],color=color)
            ax.annotate(result['name'],(x,y),xytext=(0,10),textcoords='offset points',color=color)
            ax.add_patch(Circle((x,y),profile['robot_radius_m'],fill=False,edgecolor=color,linestyle='--'))
            ax.plot([x,x+tip*np.cos(theta)],[y,y+tip*np.sin(theta)],color=color,label='Candidate '+result['name']+' fork projection')
        ax.set_xlabel(profile['frame_id']+' x (m)');ax.set_ylabel(profile['frame_id']+' y (m)');ax.set_aspect('equal')
    axes[1].set(xlim=(-1,2.2),ylim=(-1.25,1.25),title='Conditional geometry: 1.03 m circle, fork front 0.90 m')
    axes[1].legend(fontsize=8,loc='lower left')
    fig.suptitle('PROVISIONAL: Gazebo-to-map alignment and camera visibility NOT verified')
    fig.tight_layout();fig.savefig(args.output/'candidates.png',dpi=160)
    plt.close(fig)
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
