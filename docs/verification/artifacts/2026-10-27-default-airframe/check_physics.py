"""Independent sums from final SDF (not the model generator's aggregate)."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

root = Path(__file__).resolve().parent
run = next((root/'default/ros').rglob('vehicle_performance.resolved.json')).parent
report = json.loads((run/'vehicle_performance.resolved.json').read_text())
base = Path(report['calibration']['base_sdf'])
links = ET.parse(base).findall('model/link')
records = []
for link in links:
    inertial = link.find('inertial')
    m = float(inertial.findtext('mass'))
    pose = list(map(float,link.findtext('pose','0 0 0 0 0 0').split()))
    ipose = list(map(float,inertial.findtext('pose','0 0 0 0 0 0').split()))
    assert pose[3:]==[0.,0.,0.] and ipose[3:]==[0.,0.,0.]
    c = np.array(pose[:3])+ipose[:3]
    tensor = np.array([[float(inertial.findtext('inertia/'+tag,'0')) for tag in row] for row in [('ixx','ixy','ixz'),('ixy','iyy','iyz'),('ixz','iyz','izz')]])
    records.append((link.get('name'),m,c,tensor))
M = sum(r[1] for r in records)
C = sum((m*c for _,m,c,_ in records),np.zeros(3))/M
I = np.zeros((3,3))
for _,m,c,tensor in records:
    d = c-C
    I += tensor+m*(d@d*np.eye(3)-np.outer(d,d))
T = M*9.80665*6
k = T/(4*1000**2)
D = M*9.80665*math.sqrt(6**2-1)/(200/3.6)**2
assert len(records)==5
assert abs(M-1.2309012)<1e-12
assert np.allclose(C,[-.00028283770,-.000079445145,-.18694390],atol=1e-12,rtol=0)
assert np.allclose(I,report['calibration']['airframe']['aggregate_central_inertia_flu_kg_m2'],atol=1e-12,rtol=0)
motor_model = ET.parse(base.parent.parent/'x500/model.sdf')
motors = motor_model.findall("model/plugin[@name='gz::sim::systems::MulticopterMotorModel']")
assert all(abs(float(m.findtext('motorConstant'))-k)<1e-15 and float(m.findtext('maxRotVelocity'))==1000 for m in motors)
assert abs(D-float(motor_model.findtext("model/plugin[@name='bearing_only_guidance::QuadraticDrag']/coefficient")))<1e-12
# STL millimetres: X front, Y up, Z right, seeker tip at Y=162.
visual = links[0].find("visual[@name='custom_drone_mesh']")
assert visual is not None
pose = list(map(float,visual.findtext('pose').split()))
from scipy.spatial.transform import Rotation
rotation = Rotation.from_euler('xyz',pose[3:]).as_matrix()
mesh_tip = rotation@np.array([0,.162,0])+pose[:3]
mesh_com = rotation@np.array([-.00028283770,.162-.18694390,.000079445145])+pose[:3]
assert np.allclose(mesh_tip,0,atol=1e-12) and np.allclose(mesh_com,C,atol=1e-12)
result = dict(links=[dict(name=n,mass_kg=m,com_flu_m=c.tolist(),central_inertia_kg_m2=t.tolist()) for n,m,c,t in records], mass_kg=M,com_flu_m=C.tolist(),aggregate_central_inertia_flu_kg_m2=I.tolist(),maximum_thrust_n=T,per_motor_thrust_n=T/4,motor_constant=k,hover_thrust=M*9.80665/T,drag_coefficient=D,forward_at_20_m_s=D*400/M,mesh_tip_flu_m=mesh_tip.tolist(),mesh_com_flu_m=mesh_com.tolist(),inherited_motor_parameters=[{tag:m.findtext(tag) for tag in ('timeConstantUp','timeConstantDown','momentConstant')} for m in motors])
(root/'physics-check.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
