#!/usr/bin/env python3
"""Convert PGM map to Gazebo SDF world with walls and typed furniture."""
import sys
import cv2
import numpy as np
from PIL import Image

def table_sdf(name, cx, cy, w, d, top_h=0.75, leg_r=0.03, thickness=0.04):
    top_z = top_h - thickness/2
    return f'''    <model name="{name}">
      <static>true</static>
      <link name="link">
        <pose>{cx:.3f} {cy:.3f} {top_z:.3f} 0 0 0</pose>
        <collision name="top_col"><geometry><box><size>{w:.3f} {d:.3f} {thickness:.3f}</size></box></geometry></collision>
        <visual name="top_vis"><geometry><box><size>{w:.3f} {d:.3f} {thickness:.3f}</size></box></geometry>
          <material><ambient>0.4 0.25 0.15 1</ambient><diffuse>0.4 0.25 0.15 1</diffuse></material></visual>
      </link>
      <link name="leg1"><pose>{cx-w/2+0.05:.3f} {cy-d/2+0.05:.3f} {top_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry>
          <material><ambient>0.3 0.2 0.1 1</ambient></material></visual>
      </link>
      <link name="leg2"><pose>{cx+w/2-0.05:.3f} {cy-d/2+0.05:.3f} {top_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry>
          <material><ambient>0.3 0.2 0.1 1</ambient></material></visual>
      </link>
      <link name="leg3"><pose>{cx-w/2+0.05:.3f} {cy+d/2-0.05:.3f} {top_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry>
          <material><ambient>0.3 0.2 0.1 1</ambient></material></visual>
      </link>
      <link name="leg4"><pose>{cx+w/2-0.05:.3f} {cy+d/2-0.05:.3f} {top_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{leg_r}</radius><length>{top_h}</length></cylinder></geometry>
          <material><ambient>0.3 0.2 0.1 1</ambient></material></visual>
      </link>
    </model>
'''

def chair_sdf(name, cx, cy, seat_w=0.45, seat_d=0.45, seat_h=0.45, back_h=0.9):
    return f'''    <model name="{name}">
      <static>true</static>
      <link name="seat">
        <pose>{cx:.3f} {cy:.3f} {seat_h:.3f} 0 0 0</pose>
        <collision name="c"><geometry><box><size>{seat_w:.3f} {seat_d:.3f} 0.03</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{seat_w:.3f} {seat_d:.3f} 0.03</size></box></geometry>
          <material><ambient>0.2 0.2 0.6 1</ambient><diffuse>0.2 0.2 0.6 1</diffuse></material></visual>
      </link>
      <link name="back">
        <pose>{cx:.3f} {cy+seat_d/2-0.02:.3f} {(seat_h+back_h)/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><box><size>{seat_w:.3f} 0.03 {back_h-seat_h:.3f}</size></box></geometry></collision>
        <visual name="v"><geometry><box><size>{seat_w:.3f} 0.03 {back_h-seat_h:.3f}</size></box></geometry>
          <material><ambient>0.2 0.2 0.6 1</ambient></material></visual>
      </link>
      <link name="leg1"><pose>{cx-seat_w/2+0.03:.3f} {cy-seat_d/2+0.03:.3f} {seat_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual>
      </link>
      <link name="leg2"><pose>{cx+seat_w/2-0.03:.3f} {cy-seat_d/2+0.03:.3f} {seat_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual>
      </link>
      <link name="leg3"><pose>{cx-seat_w/2+0.03:.3f} {cy+seat_d/2-0.03:.3f} {seat_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual>
      </link>
      <link name="leg4"><pose>{cx+seat_w/2-0.03:.3f} {cy+seat_d/2-0.03:.3f} {seat_h/2:.3f} 0 0 0</pose>
        <collision name="c"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>0.02</radius><length>{seat_h}</length></cylinder></geometry><material><ambient>0.3 0.3 0.3 1</ambient></material></visual>
      </link>
    </model>
'''

def pgm_to_world(pgm_path, output_path, resolution=0.05, wall_height=1.2, origin_x=-100.0, origin_y=-100.0):
    img = Image.open(pgm_path)
    arr = np.array(img, dtype=np.uint8)
    h_img, w_img = arr.shape

    _, binary = cv2.threshold(arr, 128, 255, cv2.THRESH_BINARY_INV)
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(binary, connectivity=8)

    world = '''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="map_world">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
'''

    wall_id = 0
    furn_id = 0

    for i in range(1, num_labels):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < 3:
            continue
        w = stats[i, cv2.CC_STAT_WIDTH]
        h = stats[i, cv2.CC_STAT_HEIGHT]
        cx_px, cy_px = centroids[i]

        cx = cx_px * resolution + origin_x
        cy = cy_px * resolution + origin_y
        box_w = max(w * resolution, 0.08)
        box_d = max(h * resolution, 0.08)

        aspect = max(w, h) / max(min(w, h), 1)
        is_wall = (aspect > 3 and area > 20) or area > 80

        if is_wall:
            wall_id += 1
            angle = 0.0
            if aspect > 1.5 and w > h:
                pass
            elif aspect > 1.5:
                angle = 1.5708
            world += f'''    <model name="wall_{wall_id}">
      <static>true</static>
      <link name="link">
        <pose>{cx:.3f} {cy:.3f} {wall_height/2:.3f} 0 0 {angle:.3f}</pose>
        <collision name="collision"><geometry><box><size>{max(box_w,0.2):.3f} 0.15 {wall_height:.3f}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{max(box_w,0.2):.3f} 0.15 {wall_height:.3f}</size></box></geometry>
          <material><ambient>0.7 0.7 0.65 1</ambient><diffuse>0.7 0.7 0.65 1</diffuse></material></visual>
      </link>
    </model>
'''
        else:
            furn_id += 1
            if area >= 20:
                world += table_sdf(f"table_{furn_id}", cx, cy, box_w, box_d)
            else:
                world += chair_sdf(f"chair_{furn_id}", cx, cy, max(box_w, 0.15), max(box_d, 0.15))

    # Floor
    floor_w = w_img * resolution
    floor_d = h_img * resolution
    floor_cx = origin_x + floor_w / 2.0
    floor_cy = origin_y + floor_d / 2.0
    world += f'''    <model name="floor">
      <static>true</static>
      <link name="link">
        <pose>{floor_cx:.1f} {floor_cy:.1f} -0.01 0 0 0</pose>
        <collision name="collision"><geometry><box><size>{floor_w:.1f} {floor_d:.1f} 0.02</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{floor_w:.1f} {floor_d:.1f} 0.02</size></box></geometry>
          <material><ambient>0.85 0.85 0.80 1</ambient><diffuse>0.85 0.85 0.80 1</diffuse></material></visual>
      </link>
    </model>
'''

    world += '  </world>\n</sdf>\n'
    with open(output_path, 'w') as f:
        f.write(world)
    print(f'Generated {output_path}: {wall_id} walls, {furn_id} furniture (tables+chairs), 1 floor')

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print('Usage: pgm_to_gazebo_world.py <map.pgm> [output.world]')
        sys.exit(1)
    pgm_path = sys.argv[1]
    output_path = sys.argv[2] if len(sys.argv) > 2 else pgm_path.replace('.pgm', '.world')
    pgm_to_world(pgm_path, output_path)
