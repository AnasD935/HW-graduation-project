"""Generate a self-contained Webots R2025a kinematic fixture, +Y forward."""
from pathlib import Path
import cv2
import numpy as np
from math import pi

root=Path(__file__).parent/'worlds'
def shape(geo,color):
    return f'Shape {{ appearance PBRAppearance {{ baseColor {color} metalness 0 roughness 0.88 }} geometry {geo} }}'
def pose(x,y,z,content,rotation='0 0 1 0'):
    return f'Pose {{ translation {x} {y} {z} rotation {rotation} children [ {content} ] }}'
def box(w,d,h,c):
    return shape(f'Box {{ size {w} {d} {h} }}',c)
def cyl(r,h,c):
    return shape(f'Cylinder {{ radius {r} height {h} }}',c)

w="""#VRML_SIM R2025a utf8
WorldInfo { basicTimeStep 32 }
Viewpoint { orientation 1 0 0 0.55 position 0 -2.9 5.3 }
Background { skyColor [ 0.82 0.9 0.93 ] }
DirectionalLight { direction 0.1 0.3 -1 intensity 1 ambientIntensity 0.8 }
"""
w+=pose(0,.2,-.02,box(4.6,4.6,.04,'0.78 0.82 0.79'))+'\n'
for i,(x,y,h,a) in enumerate([(-1.6,.3,.22,pi/2),(0,1.9,.33,0),(1.6,.3,.45,-pi/2)],1):
    ar=cv2.aruco
    dictionary=ar.getPredefinedDictionary(ar.DICT_4X4_50)
    img=np.full((280,280),255,np.uint8)
    img[40:240,40:240]=(ar.generateImageMarker if hasattr(ar,"generateImageMarker") else ar.drawMarker)(dictionary,i,200)
    cv2.imwrite(str(root/f'tag{i}.png'),img)
    w+=f'DEF POT{i} Solid {{ name "pot{i}" translation {x} {y} {h} rotation 0 0 1 {a} children [\n'
    w+=pose(0,0,-h/2-.075,box(.22,.22,h-.15,"0.56 0.32 0.18"))
    w+=pose(0,0,-.074,cyl(.125,.15,"0.72 0.31 0.17"))+pose(0,0,.002,cyl(.119,.005,"0.22 0.11 0.05"))
    w+=pose(0,.035,.068,cyl(.008,.14,"0.11 0.42 0.22"))
    for j in range(5):
        w+=pose(0,.035,.08+j*.018,pose(.038,0,0,shape('Sphere { radius 0.034 }','0.14 0.53 0.19')),f'0 0 1 {j*2.4}')
    w+=f'''DEF LABEL{i} Pose {{ translation 0 -0.127 -0.075 children [
        Shape {{ appearance PBRAppearance {{ baseColorMap ImageTexture {{ url [ "tag{i}.png" ] filtering 0 }} metalness 0 roughness 1 }}
          geometry Box {{ size 0.126 0.002 0.126 }} }} ] }}
        ] boundingObject Pose {{ translation 0 0 -0.075 children [Cylinder {{radius 0.126 height 0.15}}] }} }}\n'''
for i,(x,y) in enumerate([(0,-.45),(-.65,1.0),(.66,-.3),(3,3)]):
    w+=f'DEF CRATE{i} Solid {{ translation {x} {y} 0.15 name "crate{i}" children [ {box(.30,.30,.30,"0.94 0.53 0.07")} ] boundingObject Box {{size 0.3 0.3 0.3}} }}\n'
w+='''DEF BOT Robot { translation 0 -1.3 0 rotation 0 0 1 0 name "ViraBot" supervisor TRUE controller "ThreePots" children [
'''
w+=pose(0,0,.066,box(.30,.45,.048,"0.05 0.28 0.28"))
w+=pose(0,-.075,.135,box(.23,.2,.105,"0.76 0.88 0.88"))
w+=pose(0,.165,.344,box(.046,.046,.59,"0.16 0.18 0.2"))
for x in [-.156,.156]:
    for y in [-.183,.183]:
        w+=pose(x,y,.046,cyl(.045,.045,"0.05 0.52 0.48"),'0 1 0 1.5708')
w+='DEF CARRIAGE Pose { translation 0 0 0.51 children ['
w+=pose(.02,.259,.105,box(.04,.21,.024,"1 .34 .02"))+pose(.02,.36,.05,cyl(.005,.1,".78 .76 .35"))
w+=''' Camera { name "Plant camera" translation -0.07 0.23 0.065 rotation 0 0 1 1.57079633 width 480 height 360 fieldOfView 1.18 near 0.01 }
] }
] boundingObject Pose { translation 0 0 0.066 children [Box {size .36 .45 .05}] } }
'''
(root/'ThreePots.wbt').write_text(w)




img[40:240,40:240]=(ar.generateImageMarker if hasattr(ar,"generateImageMarker") else ar.drawMarker)(dictionary,4,200)
cv2.imwrite(str(root/'tag4.png'),img)
with (root/'ThreePots.wbt').open('a') as f:
    f.write('\nDEF HOME_TAG Pose { translation -0.02 -1.981 0.575 rotation 0 0 1 3.14159265 children [ Shape { appearance PBRAppearance { baseColorMap ImageTexture { url [ "tag4.png" ] filtering 0 } metalness 0 roughness 1 } geometry Box { size 0.126 0.002 0.126 } } ] }\n')
