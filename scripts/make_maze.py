import random, re, os
random.seed(7)
N, S, OFF = 5, 1.6, -4.0
start = (2, 2)
visited, opened, stack = {start}, set(), [start]
while stack:
    i, j = stack[-1]
    nb = [(i+a, j+b) for a, b in ((1,0),(-1,0),(0,1),(0,-1))
          if 0 <= i+a < N and 0 <= j+b < N and (i+a, j+b) not in visited]
    if not nb:
        stack.pop(); continue
    n = random.choice(nb)
    opened.add(frozenset(((i, j), n))); visited.add(n); stack.append(n)

def wall(k, x, y, sx, sy):
    g = f"<geometry><box><size>{sx} {sy} 1</size></box></geometry>"
    m = "<material><ambient>0.8 0.8 0.75 1</ambient><diffuse>0.8 0.8 0.75 1</diffuse></material>"
    return (f'      <link name="maze{k}"><pose>{x:.3f} {y:.3f} 0.5 0 0 0</pose>\n'
            f'        <collision name="c">{g}</collision>\n'
            f'        <visual name="v">{g}{m}</visual></link>\n')

walls, k = "", 0
for i in range(N):
    for j in range(N):
        if i+1 < N and frozenset(((i,j),(i+1,j))) not in opened:
            walls += wall(k, OFF+(i+1)*S, OFF+(j+0.5)*S, 0.2, S+0.2); k += 1
        if j+1 < N and frozenset(((i,j),(i,j+1))) not in opened:
            walls += wall(k, OFF+(i+0.5)*S, OFF+(j+1)*S, S+0.2, 0.2); k += 1

p = os.path.expanduser("~/gz_yolo_project/worlds/")
s = open(p + "slam_world.sdf").read()
s = re.sub(r'\s*<link name="block\d">.*?</link>', '', s, flags=re.S)
tag = '    </model>\n\n    <model name="car">'
assert tag in s
s = s.replace(tag, walls + tag, 1)
open(p + "maze_world.sdf", "w").write(s)
print("maze walls:", k)
