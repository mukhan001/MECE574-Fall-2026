# Geometry of every object, used both for the RoboDK station and for the rendered images.
import math, numpy as np
from PIL import Image, ImageDraw, ImageFont
def box(x0,y0,z0,x1,y1,z1):
    v=[(x,y,z) for z in (z0,z1) for y in (y0,y1) for x in (x0,x1)]
    return [(v[a],v[b],v[c]) for q in ((0,2,3,1),(4,5,7,6),(0,1,5,4),(2,6,7,3),(0,4,6,2),(1,3,7,5)) for a,b,c in ((q[0],q[1],q[2]),(q[0],q[2],q[3]))]
def ring(cx,cy,z0,z1,ro,ri=0,n=40):
    T=[]
    for i in range(n):
        a,b=2*math.pi*i/n,2*math.pi*(i+1)/n; p=lambda r,t,z:(cx+r*math.cos(t),cy+r*math.sin(t),z)
        def q(A,B,C,D): T.extend([(A,B,C),(A,C,D)])
        q(p(ro,a,z0),p(ro,b,z0),p(ro,b,z1),p(ro,a,z1)); q(p(ri,a,z1),p(ro,a,z1),p(ro,b,z1),p(ri,b,z1)); q(p(ri,a,z0),p(ri,b,z0),p(ro,b,z0),p(ro,a,z0))
        if ri: q(p(ri,b,z0),p(ri,a,z0),p(ri,a,z1),p(ri,b,z1))
    return T
def text(s,x,y,z,h,vertical=False):
    f=ImageFont.truetype("/System/Library/Fonts/Supplemental/Arial Bold.ttf",40); w=int(f.getlength(s))+4
    im=Image.new("L",(w,48)); ImageDraw.Draw(im).text((2,0),s,255,font=f); a=np.array(im)>110; k=h/40; T=[]
    for r in range(0,48):
        c=0
        while c<w:
            if a[r,c]:
                e=c
                while e<w and a[r,e]: e+=1
                X0,X1=x+(c-w/2)*k,x+(e-w/2)*k; Y1=-(r-24)*k; Y0=Y1-k
                T+= box(X0,y-1,z+Y0,X1,y+1,z+Y1) if vertical else [((X0,y+Y0,z),(X1,y+Y0,z),(X1,y+Y1,z)),((X0,y+Y0,z),(X1,y+Y1,z),(X0,y+Y1,z))]
                c=e
            else: c+=1
    return T
def rot(T,a,cx,cy):
    A=np.array(T,float); c,s=math.cos(a),math.sin(a); B=A.copy(); B[...,0]=c*A[...,0]-s*A[...,1]+cx; B[...,1]=s*A[...,0]+c*A[...,1]+cy; return B
W,DK,WH,GL=(.93,.94,.96),(.13,.15,.19),(.98,.98,.99),(.55,.75,.9)
def rack(nx,ny,p=45):
    X,Y=nx*p/2+9,ny*p/2+9; body=box(-X,-Y,0,X,Y,14)+box(-X,-Y,14,-X+5,Y,60)+box(X-5,-Y,14,X,Y,60)+box(-X,-Y,46,X,Y,60); holes=[]
    for i in range(nx):
        for j in range(ny): holes+=ring((i-(nx-1)/2)*p,(j-(ny-1)/2)*p,60,61,12)
    return body,holes
def tube(): return {"glass":ring(0,0,28,105,6.5,n=16),"blood":ring(0,0,30,75,6.9,n=16),"cap":ring(0,0,103,130,8.5,n=16)}
def parts(cx,cy,yaw,CENT):
    P=[]; add=lambda n,c,T:P.append((n,c,np.array(T,float)))
    import env
    for n,c,T in env.parts(): add(n,c,T)
    add("Bench top",(.88,.90,.92),box(-900,-800,-40,2220,800,-2)); add("Bench edge",(.12,.42,.60),box(-904,-806,-40,2224,-800,-4)); add("Bench cabinets",(.82,.87,.90),sum((box(x,-620,-790,x+560,700,-60) for x in (-820,1580)),[])); add("Bench legs",(.35,.38,.42),sum((box(x,y,-850,x+60,y+60,-40) for x in (-880,600,2140) for y in (-780,720)),[]))
    for n,c,x,y,a,nx,ny in (("Inbound rack",(.16,.42,.80),cx,cy,yaw,6,4),("Buffer rack",(.48,.53,.60),-560,-250,0,3,8),("Exception rack",(.82,.20,.16),-150,-600,0,4,2),("Analyzer rack",(.16,.60,.34),1700,300,0,4,6),("STAT rack",(.95,.58,.08),1700,-300,0,4,2),("Balance return",(.35,.35,.40),1300,-600,0,4,1),("Balance tubes rack",(.35,.35,.40),-560,20,0,4,1)):
        b,h=rack(nx,ny); add(n,c,rot(b,a,x,y)); add(n+" holes",(.05,.06,.08),rot(h,a,x,y))
    for n,(x,y) in CENT.items():
        add("Centrifuge "+n,W,ring(x,y,-2,98,168,128)+ring(x,y,-2,20,168)); add("Centrifuge "+n+" trim",(.10,.45,.70),ring(x,y,98,102,168,150))
        s=1 if y>0 else -1; Yl=y+s*185
        add("Centrifuge "+n+" lid",GL,box(x-150,min(Yl,Yl+s*14),90,x+150,max(Yl,Yl+s*14),155)); add("Centrifuge "+n+" hinge",DK,box(x-60,min(Yl-s*18,Yl),60,x+60,max(Yl-s*18,Yl),104))
    add("Scanner stand",DK,box(-150,690,-2,-50,770,16)+box(-115,735,16,-85,760,150)); add("Scanner head",(.95,.75,.05),box(-135,690,110,-65,760,180)); add("Scanner window",(.95,.1,.1),box(-125,687,125,-75,690,160))
    add("Analyzer body",W,box(2030,110,-2,2180,490,430)); add("Analyzer screen",(.07,.28,.50),box(2026,200,230,2030,400,370)); add("Analyzer stripe",(.16,.60,.34),box(2025,110,60,2030,490,90))
    add("Control PC",DK,box(150,745,-2,390,765,185)); add("Control PC screen",(.20,.62,.85),box(160,742,20,380,745,175))
    L=[("INBOUND",-300,140,42),("BUFFER",-560,-490,42),("EXCEPTION",-150,-700,42),("BARCODE",-400,705,40),("ANALYZER RACK",1700,120,36),("STAT (URGENT)",1700,-395,40),("BALANCE",-775,20,34),("BALANCE RETURN",1300,-670,30),("CENTRIFUGE 1",600,200,42),("CENTRIFUGE 2",600,-735,42),("ROBOT 1",0,-190,46),("ROBOT 2",1200,-190,46)]
    add("Labels",DK,sum((text(s,x,y,0,h) for s,x,y,h in L),[]))
    Z=box(385,-650,-2,815,-640,0)+box(385,640,-2,815,650,0)+box(385,-650,-2,395,650,0)+box(805,-650,-2,815,650,0); add("Shared zone marking",(.96,.76,.10),Z)
    return P
def rotor():
    h=[]
    for k in range(8): h+=ring(80*math.cos(k*math.pi/4),80*math.sin(k*math.pi/4),56,57,12)
    return ring(0,0,22,55,112)+ring(0,0,55,82,24),h
