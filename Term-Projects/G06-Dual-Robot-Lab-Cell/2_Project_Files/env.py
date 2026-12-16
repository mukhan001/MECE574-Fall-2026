# Laboratory room around the bench (merged by colour so the RoboDK tree stays short).
from scene import box, ring, text
def parts():
    D={}
    def a(n,c,T): D.setdefault(n,[c,[]])[1].extend(T)
    F=-850
    for i in range(22):
        for j in range(12):
            x,y=-3200+i*320,-2000+j*320; (a("Env floor A",(.80,.83,.85),box(x,y,F-8,x+317,y+317,F)) if (i+j)%2 else a("Env floor B",(.73,.77,.80),box(x,y,F-8,x+317,y+317,F)))
    a("Env walls",(.88,.92,.94),box(-3200,1830,F,3900,1860,2200)); a("Env wall band",(.20,.55,.62),box(-3200,1822,-40,3900,1830,60))
    a("Env skirting",(.45,.50,.54),box(-3200,1815,F,3900,1830,F+90))
    # window
    for x0 in (-1500,):
        a("Env glass",(.62,.82,.95),box(x0,1818,300,x0+900,1828,900)); a("Env white",(.97,.97,.98),box(x0-40,1810,260,x0+940,1830,300)+box(x0-40,1810,900,x0+940,1830,940)+box(x0-40,1810,300,x0,1830,900)+box(x0+900,1810,300,x0+940,1830,900)+box(x0+435,1810,300,x0+465,1830,900))
    # wall sign
    a("Env sign",(.10,.35,.55),box(50,1812,810,1150,1828,980)); a("Env sign text",(.98,.98,.99),text("CLINICAL LABORATORY",600,1808,900,86,True))
    # base cabinets along the wall and their doors
    for i in range(6):
        x=-1250+i*500; a("Env white",(.97,.97,.98),box(x,1430,F+60,x+495,1800,-70)); a("Env doors",(.70,.80,.86),box(x+14,1422,F+90,x+240,1430,-95)+box(x+255,1422,F+90,x+481,1430,-95)); a("Env steel",(.55,.58,.62),box(x+205,1412,-330,x+222,1422,-200)+box(x+273,1412,-330,x+290,1422,-200))
    a("Env counter",(.33,.37,.42),box(-1270,1405,-70,1770,1810,-35))
    # shelves with reagent bottles
    for z in (300,560):
        a("Env shelf",(.72,.58,.42),box(-250,1600,z,1450,1815,z+24))
        for k in range(15):
            x=-180+k*112; c=[("Env bottle amber",(.70,.38,.10)),("Env bottle blue",(.15,.45,.78)),("Env bottle green",(.15,.60,.42))][(k+z//100)%3]
            h=105+(k*37)%60; a(*c,ring(x,1700,z+24,z+24+h,36,n=18)); a("Env white",(.97,.97,.98),ring(x,1700,z+24+h,z+24+h+26,18,n=14)); a("Env labels",(.96,.94,.85),box(x-24,1660,z+50,x+24,1663,z+95))
    # microscope and monitor on the counter
    a("Env dark",(.16,.18,.22),box(-1010,1560,-35,-830,1720,-10)+box(-945,1680,-10,-895,1725,190)+box(-965,1560,165,-875,1725,205)+ring(-920,1590,90,165,24)+ring(-920,1590,205,270,20))
    a("Env dark",(.16,.18,.22),box(280,1640,90,760,1665,390-110)+box(495,1650,-30,545,1680,90)+box(430,1600,-35,610,1720,-25)); a("Env screen",(.18,.62,.80),box(292,1636,102,748,1641,268))
    # sample refrigerator
    a("Env white",(.97,.97,.98),box(1850,1400,F,2450,1810,900)); a("Env fridge glass",(.45,.68,.82),box(1890,1392,-600,2410,1400,700)); a("Env sign text",(.98,.98,.99),text("SAMPLES 4°C",2150,1388,620,62,True)); a("Env sign",(.10,.35,.55),box(1870,1394,730,2430,1401,860)); a("Env steel",(.55,.58,.62),box(1905,1372,-100,1925,1392,300))
    # end guards, stack light, bin, stool
    for x in (-960,2260):
        a("Env posts",(.96,.76,.10),box(x-14,-790,F,x+14,-762,520)+box(x-14,762,F,x+14,790,520)+box(x-14,-790,500,x+14,790,520)); a("Env guard",(.72,.88,.95),box(x-3,-760,0,x+3,760,498))
    a("Env posts2",(.30,.33,.37),ring(1000,770,-2,70,14,n=16))
    for z,c,n in ((70,(.12,.75,.30),"green"),(100,(.98,.78,.10),"yellow"),(130,(.90,.15,.12),"red")): a("Env light "+n,c,ring(1000,770,z,z+28,24,n=20))
    a("Env bin",(.95,.80,.10),box(-1350,-900,F,-1080,-640,F+560)); a("Env bin lid",(.75,.12,.12),box(-1365,-915,F+560,-1065,-625,F+600))
    a("Env steel",(.55,.58,.62),ring(650,-1120,F+30,-330,26)+ring(650,-1120,F,F+30,190)); a("Env stool",(.10,.40,.62),ring(650,-1120,-330,-270,175))
    return [(n,c,t) for n,(c,t) in D.items()]
