"""Closed low-poly mannequin geometry driven directly by posed joints."""
import math

def mannequin_faces(points):
    faces=[]
    def shell(a,b,radius,depth=1.0):
        if a not in points or b not in points:return
        start=points[a];end=points[b]
        direction=[end[i]-start[i] for i in range(3)]
        length=math.sqrt(sum(v*v for v in direction))
        if length<.001:return
        axis=[v/length for v in direction]
        ref=[0,1,0] if abs(axis[1])<.9 else [1,0,0]
        u=[axis[1]*ref[2]-axis[2]*ref[1],axis[2]*ref[0]-axis[0]*ref[2],axis[0]*ref[1]-axis[1]*ref[0]]
        n=math.sqrt(sum(v*v for v in u));u=[v/n for v in u]
        v=[axis[1]*u[2]-axis[2]*u[1],axis[2]*u[0]-axis[0]*u[2],axis[0]*u[1]-axis[1]*u[0]]
        rings=[]
        for t,r in ((-.06,.55),(.25,1),(.75,.85),(1.06,.5)):
            rings.append([[start[k]+direction[k]*t+radius*r*(u[k]*math.cos(j*math.pi/3)+depth*v[k]*math.sin(j*math.pi/3)) for k in range(3)] for j in range(6)])
        faces.append(list(reversed(rings[0])));faces.append(rings[-1])
        for arow,brow in zip(rings,rings[1:]):
            for j in range(6):faces.append([arow[j],arow[(j+1)%6],brow[(j+1)%6],brow[j]])
    for a,b,r,d in [(1,14,85,.65),(14,17,80,.62),(17,18,100,.6),(18,22,26,1),(22,23,60,.85),
                    (3,4,43,1),(9,10,43,1),(4,5,28,1),(10,11,28,1),(5,6,28,.65),(11,12,28,.65),
                    (25,27,27,1),(56,58,27,1),(27,28,21,1),(58,59,21,1),(28,29,19,.65),(59,60,19,.65)]:
        shell(a,b,r,d)
    return faces
