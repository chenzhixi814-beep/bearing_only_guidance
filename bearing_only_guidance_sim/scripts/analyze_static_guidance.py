#!/usr/bin/env python3
"""Offline static scan followed by matched kinematic comparisons (not PX4 flight).

The surrogate applies acceleration immediately and assumes the corresponding
PX4 desired attitude is reached instantly. It cannot verify visibility through
attitude transitions. Range is used only for evaluation termination.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import numpy as np
from camera_up import default_camera
from static_constraints import (StaticSelector, load_limits, nominal, acceleration_attitude,
                                attitude_quaternion)
from pn_math import geometry, acceleration
from target_drone_trajectory import trajectory, target_velocity


def scan(output, camera, limits):
    rows=[]
    selector=StaticSelector(camera,limits,'static_filter')
    start=time.perf_counter()
    for elevation in range(-30,91,10):
        for azimuth in range(-90,91,15):
            az,el=map(math.radians,(azimuth,elevation))
            sight=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),-math.sin(el)])
            feasible=total=0
            # Static grid: yaw held north, vertical acceleration zero, no previous command.
            for an in np.linspace(-5,5,11):
                for ae in np.linspace(-5,5,11):
                    total+=1
                    feasible+=selector.verify((an,ae,0,0),sight,(0,0,0),.02)[0]
            result=selector.select((0,0,0,0),sight,(0,0,0))
            selector.reset()
            rows.append(dict(elevation_deg=elevation,azimuth_deg=azimuth,grid_feasible=feasible,
                             grid_total=total,selector_feasible=result.feasible,
                             selector_ms=result.elapsed_ms,reason=result.reason))
    with (output/'static_scan.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    return dict(samples=len(rows),grid_commands=sum(r['grid_total'] for r in rows),
                grid_feasible=sum(r['grid_feasible'] for r in rows),
                selector_feasible=sum(r['selector_feasible'] for r in rows),
                selector_max_ms=max(r['selector_ms'] for r in rows),
                selector_over_20ms=sum(r['selector_ms']>20 for r in rows),wall_seconds=time.perf_counter()-start)


def compare(camera, limits, scenario, speed, method, mode):
    if method in ('pn', 'pursuit') and not limits['methods'][method]['truth']:
        raise ValueError(f'Offline ideal truth comparison requires methods.{method}.truth=true; no LOS estimator is simulated')
    # Same NED initial own state and target profile across every method/mode.
    p=np.array([0.,0.,-10.]); velocity=np.zeros(3)
    selector=StaticSelector(camera,limits,mode)
    correction=loss=saturation=allocation_limited=0; times=[]; ranges=[]; desired_margins=[]
    last_heading=0.; stop='120s'; dt=.02
    start_enu=(200.,0.,50.)
    pn_law='priority_allocation' if method in ('pn',) else None
    for step in range(6001):
        t=step*dt
        if scenario=='point':
            target=np.array([0.,200.,-50.]); target_v=np.zeros(3)
        else:
            pose=trajectory(scenario,t,start_enu,(0,0,50),speed=speed,amplitude=50,wavelength=200)
            v=target_velocity(scenario,pose,speed,(0,0,50))
            target=np.array([pose.y,pose.x,-pose.z]);target_v=np.array([v[1],v[0],-v[2]])
        r=target-p; distance=float(np.linalg.norm(r)); ranges.append(distance)
        if distance<=10:
            stop='10m';break
        geo=geometry(r,target_v-velocity)
        u=geo[0]
        if math.hypot(*u[:2])>1e-6: last_heading=math.atan2(u[1],u[0])
        values={k:v for k,v in limits['methods'][method].items() if k != 'truth'}
        if method in ('pn',):
            raw,_,pn_diagnostic=acceleration(geo,velocity,values,limits['accel_max'])
            allocation_limited+=pn_diagnostic['allocation_limited']
        else:
            raw=nominal(method,geo,velocity,target_v,values.get('speed',values.get('closing_speed',1.)),
                        values.get('velocity_gain',1.),limits['accel_max'])
        result=selector.select((*raw,last_heading),u,velocity,dt)
        times.append(result.elapsed_ms)
        correction+=result.corrected
        saturation+=math.hypot(*raw)>=limits['accel_max']-1e-6
        if result.command is None:
            stop='infeasible';break
        command=result.command
        selector.record_execution(command)
        try:
            matrix,_,_=acceleration_attitude(command[:3],command[3],limits)
        except ValueError:
            # Larger accel_max can request a non-upright body-z; the real node
            # leaves the desired attitude undefined and the static mapping rejects it.
            stop='non-upright';break
        projection=camera.project(u,attitude_quaternion(matrix))
        loss+=not projection['visible']
        if projection['margin_px'] is not None:
            desired_margins.append(min(projection['margin_px']))
        # Ideal acceleration plant; actual attitude dynamics deliberately absent.
        p+=velocity*dt+.5*np.asarray(command[:3])*dt**2
        velocity+=np.asarray(command[:3])*dt
    return dict(scenario=scenario,target_speed=speed,method=method,mode=mode,pn_law=pn_law,
                end=t,stop=stop,minimum_range_m=min(ranges),final_range_m=ranges[-1],
                corrections=correction,desired_loss_steps=loss,nominal_saturation_steps=saturation,
                pn_allocation_limited_steps=allocation_limited if method in ('pn',) else None,
                minimum_desired_margin_px=min(desired_margins,default=None),
                max_selector_ms=max(times,default=0),p99_selector_ms=float(np.percentile(times,99)) if times else 0,
                over_20ms=sum(x>20 for x in times))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',required=True)
    parser.add_argument('--guidance-config',type=Path,default=None)
    args=parser.parse_args()
    output=Path(args.output);output.mkdir(parents=True,exist_ok=True)
    camera,limits=default_camera(),load_limits(args.guidance_config)
    if limits.get('command_mode', 'acceleration') == 'attitude':
        parser.error('attitude mode has no executed acceleration records; this ideal acceleration analysis is unsupported')
    static=scan(output,camera,limits)
    results=[compare(camera,limits,scenario,speed,method,mode)
             for scenario,speed in [('point',0),('straight',10),('straight',20),('sine',10),('sine',20)]
             for method in ('pursuit','pn','parallel_truth')
             for mode in ('off','static_filter')]
    data=dict(model='ideal acceleration and instantaneous desired attitude; NOT PX4 closed loop',
              camera=camera.config,limits=limits,dt_s=.02,
              history='explicit simulated execution; no PX4 hold dynamics',
              px4_actual_parameters=None,scan=static,comparison=results)
    (output/'comparison.json').write_text(json.dumps(data,indent=2)+'\n')
    lines=['# 离线即时约束对照', '',
           '模型：理想加速度积分，姿态瞬间到达 PX4 期望姿态。不是 PX4 飞行结果；不包含姿态过渡、延迟、扰动。',
           '统一初态：本机 NED (0,0,-10)，速度零；目标 ENU (200,0,50)，各方法需求参数见本次 limits。',
           '静态扫描先于选择器比较；固定 yaw=0、a_D=0，网格仅是可行域切片，不能证明全域无解。', '',
           f'扫描摘要：`{json.dumps(static)}`', '',
           '|目标|速度|方法|约束|结束(s)|原因|最近距离(m)|修正步|期望失视步|最低像素裕量|P99(ms)|最大(ms)|超20ms步|',
           '|---|---:|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in results:
        margin=r['minimum_desired_margin_px']
        lines.append(f"|{r['scenario']}|{r['target_speed']}|{r['method']}|{r['mode']}|{r['end']:.2f}|{r['stop']}|{r['minimum_range_m']:.2f}|{r['corrections']}|{r['desired_loss_steps']}|{'—' if margin is None else f'{margin:.2f}'}|{r['p99_selector_ms']:.2f}|{r['max_selector_ms']:.2f}|{r['over_20ms']}|")
    lines.extend(['', '实际姿态像素裕量、实际失视和 PX4 闭环接近性能需人工接管后记录 `/sim/guidance/constraints`。',
                  '约束无解与截止时间退出属于实验结果，不应隐藏或当作拦截成功。Python/SLSQP 不提供硬实时保证。'])
    (output/'comparison.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(static))


if __name__=='__main__':main()
