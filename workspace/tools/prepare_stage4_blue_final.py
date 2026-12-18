#!/usr/bin/env python3
"""New fixed development/test layouts using the verified physical fixture generator."""
from pathlib import Path
import subprocess,json
R=Path(__file__).resolve().parents[1];source=(R/'tools/prepare_stage4_active.py').read_text();source=source.replace("root=R/'log/stage4/active_vision_20261026'","root=R/'log/stage4/blue_final_20261026'");start=source.index('scenarios=[');end=source.index('\nfor a in scenarios:',start)
scenarios=[{'id':600,'split':'development','yellow':[4.49,4.015,.8],'blue':[4.70,3.92,.67],'yaw':.74,'light':.83},{'id':610,'split':'test','yellow':[4.52,4.015,.8],'blue':[4.705,3.93,.67],'yaw':.52,'light':.76},{'id':611,'split':'test','yellow':[4.48,3.99,.8],'blue':[4.675,3.89,.67],'yaw':-.61,'light':.94},{'id':612,'split':'test','yellow':[4.51,3.975,.8],'blue':[4.69,3.91,.67],'yaw':.3,'light':.87,'blue_absent':True}]
source=source[:start]+'scenarios='+repr(scenarios)+source[end:];source=source.replace("world.write(folder/'world.sdf'", "\n if a.get('blue_absent'):w.remove(w.find(\"model[@name='blue_box']\"))\n world.write(folder/'world.sdf'")
source=source.replace("(folder/'manifest.json').write_text", "\n if a.get('blue_absent'):a['objects']=[x for x in a['objects'] if x['name']!='blue_box']\n (folder/'manifest.json').write_text")
source=source.replace('active_vision_scenarios_20261026.json','blue_final_scenarios_20261026.json').replace('500 development;510,511 final heldout','600 development;610,611 positive test;612 blue absent test')
# Owned generator code reused verbatim except explicit new scenarios/output and absent negative.
exec(compile(source,str(R/'tools/prepare_stage4_active.py'),'exec'),{'__file__':str(R/'tools/prepare_stage4_active.py'),'__name__':'__main__'})
