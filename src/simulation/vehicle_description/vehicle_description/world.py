from math import pi, atan2, hypot
import xml.etree.ElementTree as ET

def add(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent,tag,attrs)
    if value is not None:
        node.text = str(value)
    return node

def write_world(filename, xy, wheelbase, track_width, wheel_radius, mass, start_yaw=None):
    """写入一次仿真专用的 SDF，不改动源码和安装目录。"""
    L, TRACK, R, MASS = wheelbase, track_width, wheel_radius, mass

    def shape(link, kind, size, color, pose='0 0 0 0 0 0', name='surface', solid=True):
        for tag in (['collision','visual'] if solid else ['visual']):
            part = add(link,tag,name=name)
            add(part,'pose',pose)
            geo = add(add(part,'geometry'),kind)
            if kind == 'box':
                add(geo,'size',size)
            else:
                add(geo,'radius',R)
                add(geo,'length',.12)
            if tag == 'visual':
                material = add(part,'material')
                for k in ['ambient','diffuse']:
                    add(material,k,color)

    def link(name,x,y,z,mass,inertia):
        node = add(car,'link',name=name)
        add(node,'pose',f'{x} {y} {z} 0 0 0')
        inertial = add(node,'inertial')
        add(inertial,'mass',mass)
        tensor = add(inertial,'inertia')
        for key,value in zip(['ixx','iyy','izz'],inertia):
            add(tensor,key,value)
        return node

    def joint(name,parent,child,axis):
        node = add(car,'joint',name=name,type='revolute')
        add(node,'parent',parent)
        add(node,'child',child)
        ax = add(node,'axis')
        add(ax,'xyz',axis)
        if name.startswith('steer'):
            limits = add(ax,'limit')
            add(limits,'lower',-.55)
            add(limits,'upper',.55)
            add(limits,'effort',1000000)

    sdf = ET.Element('sdf',version='1.8')
    world = add(sdf,'world',name='eight')
    physics = add(world,'physics',name='dart',type='ignored')
    add(physics,'max_step_size',.001)
    add(physics,'real_time_factor',0)
    add(world,'plugin',filename='ignition-gazebo-physics-system',name='ignition::gazebo::systems::Physics')
    add(world,'plugin',filename='libfr07-driver.so',name='Driver')
    floor = add(world,'model',name='track')
    add(floor,'static','true')
    ground = add(floor,'link',name='ground')
    size = max(60, 2*abs(xy).max()+10)
    shape(ground,'box',f'{size} {size} 0.1','0.25 0.29 0.33 1','0 0 -0.05 0 0 0')
    path = [*xy[:-1:40], xy[-1]]
    for i,((x,y),(a,b)) in enumerate(zip(path,path[1:])):
        shape(ground,'box',f'{hypot(b-y,a-x)} .07 .002','1 .78 .2 1',
              f'{(x+a)/2} {(y+b)/2} .001 0 0 {atan2(b-y,a-x)}',f'mark{i}',False)
    car = add(world,'model',name='fr07')
    pose = '0 0 .002 0 0 0' if start_yaw is None else f'{xy[0,0]} {xy[0,1]} .002 0 0 {start_yaw}'
    add(car,'pose',pose)
    m = MASS-24.2
    body = link('body',L/2,0,.38,m,[m*t/12 for t in (.525**2+.22**2,1.32**2+.22**2,1.32**2+.525**2)])
    shape(body,'box','1.32 .525 .22','0 .55 .72 1')
    shape(body,'box','.08 .42 .02','1 .8 .3 1','.55 0 .115 0 0 0','nose',False)
    for side,y in [('left',TRACK/2),('right',-TRACK/2)]:
        hub = 'hub_'+side
        link(hub,L,y,R,.1,[.0001]*3)
        joint('steer_'+side,'body',hub,'0 0 1')
        for axle,x in [('front',L),('rear',0)]:
            name = axle+'_'+side
            ix = 6*(3*R**2+.12**2)/12
            wheel = link(name+'_wheel',x,y,R,6,[ix,3*R**2,ix])
            shape(wheel,'cylinder',None,'.04 .04 .04 1',f'0 0 0 {pi/2} 0 0')
            joint(name,hub if x else 'body',name+'_wheel','0 1 0')
    ET.indent(sdf)
    ET.ElementTree(sdf).write(filename,encoding='utf-8',xml_declaration=True)
