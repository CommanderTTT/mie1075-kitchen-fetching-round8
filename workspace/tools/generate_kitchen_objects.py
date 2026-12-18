#!/usr/bin/env python3
"""Generate project-owned rigid object assets and consistent approximate inertia."""
import json,sys,math,xml.etree.ElementTree as E
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'src/perception_stage2'))
from perception_stage2.kitchen_registry import OBJECTS
OUT=R/'src/mobile_manipulator_gazebo/models/kitchen_objects';OUT.mkdir(parents=True,exist_ok=True)

def frustum(path,r0,r1,h,n=32):
 verts=[(r*math.cos(2*math.pi*i/n),r*math.sin(2*math.pi*i/n),z) for z,r in [(0,r0),(h,r1)] for i in range(n)];lines=['# project-owned closed convex frustum, metres']+['v '+' '.join(map(str,v)) for v in verts]
 for i in range(n):j=(i+1)%n;lines+=['f %d %d %d'%(i+1,j+1,n+j+1),'f %d %d %d'%(i+1,n+j+1,n+i+1)]
 lines+=['f '+' '.join(map(str,reversed(range(1,n+1)))),'f '+' '.join(map(str,range(n+1,2*n+1)))];path.write_text('\n'.join(lines)+'\n')

def main():
 manifests={}
 for name,s in OBJECTS.items():
  volume=[]
  for part in s['parts']:
   z=(np.arange(2000)+.5)/2000*part['height']+part['bottom'];rr=part['radius']+(part.get('top_radius',part['radius'])-part['radius'])*(z-part['bottom'])/part['height'];dv=np.pi*rr**2*part['height']/len(z);volume.append((z,rr,dv))
  total=sum(v.sum() for _,_,v in volume);com=sum((z*v).sum() for z,_,v in volume)/total;Ixx=sum(((rr**2/4+(z-com)**2)*v).sum() for z,rr,v in volume)*s['mass']/total;Izz=sum((rr**2*v/2).sum() for _,rr,v in volume)*s['mass']/total
  sdf=E.Element('sdf',version='1.9');model=E.SubElement(sdf,'model',name=name);E.SubElement(model,'static').text='false';link=E.SubElement(model,'link',name='link');inert=E.SubElement(link,'inertial');E.SubElement(inert,'pose').text=f'0 0 {com-s["height"]/2} 0 0 0';E.SubElement(inert,'mass').text=str(s['mass']);I=E.SubElement(inert,'inertia')
  for k,v in [('ixx',Ixx),('iyy',Ixx),('izz',Izz),('ixy',0),('ixz',0),('iyz',0)]:E.SubElement(I,k).text=str(v)
  for part in s['parts']:
   for tag in ['collision','visual']:
    node=E.SubElement(link,tag,name=part['name']);z=part['bottom']+(part['height']/2 if part['kind']=='cylinder' else 0)-s['height']/2;E.SubElement(node,'pose').text=f'0 0 {z} 0 0 0';g=E.SubElement(node,'geometry')
    if part['kind']=='cylinder':c=E.SubElement(g,'cylinder');E.SubElement(c,'radius').text=str(part['radius']);E.SubElement(c,'length').text=str(part['height'])
    else:
     asset=name+'_shoulder.obj';frustum(OUT/asset,part['radius'],part['top_radius'],part['height']);E.SubElement(E.SubElement(g,'mesh'),'uri').text='model://kitchen_objects/'+asset
    if tag=='visual':
     m=E.SubElement(node,'material')
     for k in ['ambient','diffuse']:E.SubElement(m,k).text=' '.join(map(str,part['color']))
    else:
     surface=E.SubElement(node,'surface');fric=E.SubElement(E.SubElement(surface,'friction'),'ode');E.SubElement(fric,'mu').text='1.0';E.SubElement(fric,'mu2').text='1.0'
  # Thin visual-only plain label, no additional contact mass/collision surfaces.
  label=E.SubElement(link,'visual',name='plain_label');E.SubElement(label,'pose').text=f'0 {-s["radius"]-.0004} {(.065 if name=="mustard_bottle" else .05)-s["height"]/2} 0 0 0';box=E.SubElement(E.SubElement(label,'geometry'),'box');E.SubElement(box,'size').text='.030 .0005 .028';mat=E.SubElement(label,'material');E.SubElement(mat,'ambient').text='.93 .91 .80 1';E.SubElement(mat,'diffuse').text='.93 .91 .80 1'
  from PIL import Image,ImageDraw,ImageFont
  im=Image.new('RGB',(256,192),(237,232,204));draw=ImageDraw.Draw(im);font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',30);text='MUSTARD' if name=='mustard_bottle' else 'SALT';draw.text((128,96),text,font=font,fill=(25,25,25),anchor='mm');im.save(OUT/(name+'_label.png'))
  pbr=E.SubElement(mat,'pbr');metal=E.SubElement(pbr,'metal');E.SubElement(metal,'albedo_map').text='model://kitchen_objects/'+name+'_label.png';E.SubElement(metal,'roughness').text='.9';E.SubElement(metal,'metalness').text='0'
  E.indent(sdf);E.ElementTree(sdf).write(OUT/(name+'.sdf'),encoding='unicode',xml_declaration=True);manifests[name]={'height_m':s['height'],'diameter_m':2*s['radius'],'mass_kg':s['mass'],'com_from_bottom_m':com,'inertia_kg_m2':{'ixx':Ixx,'iyy':Ixx,'izz':Izz},'origin':'bounding-cylinder geometric centre','grasp_band_from_bottom':s['grasp_band_from_bottom'],'collision_parts':[p['name'] for p in s['parts']],'collision_friction_fixed_mu':1.,'mass_model':'approximate uniform density across disjoint solids,2000 axial slices per part; no commercial product measurement'}
 (OUT/'physical_manifest.json').write_text(json.dumps(manifests,indent=2)+'\n');print(json.dumps(manifests,indent=2))
if __name__=='__main__':main()
