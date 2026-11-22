"""
从 STL 切面精确提取 2D 轮廓与开孔并导出 1:1 标准 AutoCAD R2010 激光切割 DXF 文件
"""

import ezdxf
from ezdxf import units
import struct
from collections import defaultdict
import math
import shutil

def extract_polygons(stl_path, z_slice):
    segs = []
    with open(stl_path, 'rb') as f:
        f.read(84)
        while True:
            data = f.read(50)
            if len(data) < 50:
                break
            floats = struct.unpack('<12f', data[:48])
            v = [floats[3:6], floats[6:9], floats[9:12]]
            pts = []
            for i in range(3):
                p1, p2 = v[i], v[(i+1)%3]
                z1, z2 = p1[2], p2[2]
                if (z1 < z_slice <= z2) or (z2 < z_slice <= z1):
                    t = (z_slice - z1) / (z2 - z1)
                    x = p1[0] + t * (p2[0] - p1[0])
                    y = p1[1] + t * (p2[1] - p1[1])
                    pts.append((round(x, 2), round(y, 2)))
            if len(pts) == 2 and pts[0] != pts[1]:
                segs.append((pts[0], pts[1]))
                
    adj = defaultdict(set)
    for p1, p2 in segs:
        adj[p1].add(p2)
        adj[p2].add(p1)
        
    visited = set()
    loops = []
    for start in list(adj.keys()):
        if start in visited:
            continue
        loop = [start]
        visited.add(start)
        curr = start
        while True:
            found = False
            for nxt in adj[curr]:
                if nxt not in visited:
                    visited.add(nxt)
                    loop.append(nxt)
                    curr = nxt
                    found = True
                    break
            if not found:
                break
        if len(loop) >= 3:
            area = 0.0
            for i in range(len(loop)):
                p1 = loop[i]
                p2 = loop[(i+1)%len(loop)]
                area += (p1[0]*p2[1] - p2[0]*p1[1])
            area = abs(area) * 0.5
            xs = [p[0] for p in loop]
            ys = [p[1] for p in loop]
            min_x, max_x = min(xs), max(xs)
            min_y, max_y = min(ys), max(ys)
            w = max_x - min_x
            h = max_y - min_y
            cx = sum(xs)/len(xs)
            cy = sum(ys)/len(ys)
            loops.append({
                'pts': loop,
                'area': area,
                'bbox': (min_x, max_x, min_y, max_y),
                'size': (round(w, 2), round(h, 2)),
                'center': (round(cx, 2), round(cy, 2))
            })
    loops.sort(key=lambda l: l['area'], reverse=True)
    return loops

def export_dxf(loops, dxf_path, title, annotations=[]):
    doc = ezdxf.new('R2010', setup=True)
    doc.units = units.MM
    doc.header['$INSUNITS'] = 4
    msp = doc.modelspace()
    
    doc.layers.add('CUT_OUTLINE', color=7, lineweight=50) # 白色外框
    doc.layers.add('CUT_HOLES', color=1, lineweight=35)   # 红色切孔
    doc.layers.add('ENGRAVE_TEXT', color=3, lineweight=18) # 绿色刻字
    
    # 轮廓
    outline = loops[0]['pts']
    msp.add_lwpolyline(outline, close=True, dxfattribs={'layer': 'CUT_OUTLINE'})
    
    # 孔
    for h in loops[1:]:
        cx, cy = h['center']
        w, h_sz = h['size']
        if abs(w - h_sz) < 0.2:
            r = w / 2.0
            msp.add_circle((cx, cy), r, dxfattribs={'layer': 'CUT_HOLES'})
        else:
            msp.add_lwpolyline(h['pts'], close=True, dxfattribs={'layer': 'CUT_HOLES'})
            
    for text, pos, height in annotations:
        msp.add_text(text, dxfattribs={'layer': 'ENGRAVE_TEXT', 'height': height}).set_placement(pos)
        
    doc.saveas(dxf_path)
    print(f'Saved {dxf_path} with {len(loops)-1} holes and {len(annotations)} annotations.')

def main():
    # 纠正 STL 颠倒问题并提取轮廓
    # 底板.stl 实际是上层板 (Z=105~110)
    # 上层板.stl 实际是底板 (Z=32~37)
    top_loops = extract_polygons('分散实训/底板.stl', 107.5)
    bot_loops = extract_polygons('分散实训/上层板.stl', 34.5)

    bot_annot = [
        ('CHASSIS BASE 230x150x5', (15, 68), 4.0),
        ('TB6612', (70, 18), 3.0),
        ('LM2596', (165, 18), 3.0),
        ('BATTERY 3S', (110, -30), 3.5),
        ('SW', (120, 60), 2.5),
        ('FUSE', (150, 60), 2.5),
        ('I2C HUB', (20, -62), 2.5),
        ('5V/GND', (210, -20), 2.5),
        ('TOF-C', (25, 0), 2.5),
        ('TOF-L', (25, -45), 2.5),
        ('TOF-R', (25, 45), 2.5),
    ]

    top_annot = [
        ('UPPER ELECTRONICS 180x120x5', (50, 52), 4.0),
        ('STM32F103', (90, -25), 3.5),
        ('OLED', (155, -40), 3.0),
        ('MPU6050', (200, -35), 2.5),
        ('K1', (200, 12), 2.5),
        ('K2', (207, 12), 2.5),
        ('K3', (214, 12), 2.5),
        ('BEEP', (214, 25), 2.5),
    ]

    export_dxf(bot_loops, '分散实训/底盘主板_230x150_激光切割.dxf', '底盘主板', bot_annot)
    export_dxf(top_loops, '分散实训/上层电器板_180x120_激光切割.dxf', '上层电器板', top_annot)

    # 生成命名正确的对应 STL 文件，彻底解决队友切错/打错的隐患
    shutil.copyfile('分散实训/上层板.stl', '分散实训/底盘主板_230x150x5_真实底板.stl')
    shutil.copyfile('分散实训/底板.stl', '分散实训/上层电器板_180x120x5_真实上层板.stl')
    print('Generated corrected STL files with clear naming.')

if __name__ == '__main__':
    main()
