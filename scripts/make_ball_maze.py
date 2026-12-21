import random, sys, os
seed = int(sys.argv[1]) if len(sys.argv) > 1 else random.randrange(10**6)
rng = random.Random(seed)
N, S, OFF = 5, 1.6, -4.0
P = os.path.expanduser("~/gz_yolo_project/worlds/")
s = open(P + "maze_world.sdf").read()
assert '<sensor name="lidar"' in s and '<model name="car">' in s
CAM = ('<sensor name="camera" type="camera"><pose>0.12 0 0.02 0 0 0</pose>'
       '<always_on>1</always_on><update_rate>10</update_rate><topic>camera</topic>'
       '<camera><horizontal_fov>1.4</horizontal_fov>'
       '<image><width>640</width><height>480</height><format>R8G8B8</format></image>'
       '<clip><near>0.05</near><far>20</far></clip></camera></sensor>\n        ')
s = s.replace('<sensor name="lidar"', CAM + '<sensor name="lidar"', 1)
RGB = {"Red": "1 0 0", "Orange": "1 0.5 0", "Pink": "1 0.4 0.7",
       "Purple": "0.5 0 0.6", "Yellow": "1 1 0", "White": "1 1 1"}
names = ["Red"] + rng.sample([n for n in RGB if n != "Red"], 3)
cells = rng.sample([(i, j) for i in range(N) for j in range(N) if (i, j) != (2, 2)], 4)
xml, log = "", [f"seed {seed}"]
for n, (i, j) in zip(names, cells):
    x = OFF + (i + 0.5) * S + rng.uniform(-0.4, 0.4)
    y = OFF + (j + 0.5) * S + rng.uniform(-0.4, 0.4)
    c = RGB[n]
    xml += (f'    <model name="ball_{n.lower()}"><static>true</static><pose>{x:.3f} {y:.3f} 0.1 0 0 0</pose>'
            f'<link name="l"><visual name="v"><geometry><sphere><radius>0.1</radius></sphere></geometry>'
            f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material></visual></link></model>\n')
    log.append(f"{n}: x={x:.2f} y={y:.2f}")
s = s.replace('<model name="car">', xml + '    <model name="car">', 1)
open(P + "maze_balls.sdf", "w").write(s)
print("\n".join(log))
