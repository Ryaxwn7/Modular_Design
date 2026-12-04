"""Orthographic projections from current candidate STEP and retained native SolidWorks facets."""
from check_motion import *
from PIL import Image,ImageDraw,ImageFont

REMOVED={"CC_Fork_cheek","CC_Driven_cheek","CC_Fork_bridge","CC_Tube_socket","CC_Tube_extension","MD_lower_tube","RT28AU_back_body"}
def preview(folder,parts):
    scene=Scene(folder,"B")
    items=[(triangles(p),{"spine":(160,206,203),"fasteners":(69,79,87)}.get(p.stem,(121,150,166))) for p in parts]
    retained=[(xyz-scene.pivot)@scene.F for n,k,xyz,*_ in scene.leaves if n.startswith("CC_Distal-") and k not in REMOVED]
    items+= [(a.reshape(-1,3,3),(198,181,149)) for a in retained]
    tris=np.concatenate([m for m,c in items]);colors=np.concatenate([np.tile(c,(len(m),1)) for m,c in items])
    bg="#f9faf8";img=Image.new("RGB",(1600,850),bg);draw=ImageDraw.Draw(img)
    font=lambda sz:ImageFont.truetype("C:/Windows/Fonts/msyh.ttc",sz)
    draw.text((63,39),"B 案足端  /  一体式背座与三点着地结构",font=font(40),fill="#19343b")
    def panel(v,region,mask,title):
        t=tris[mask];col=colors[mask];v=np.array(v,dtype=float);v/=np.linalg.norm(v)
        u=np.cross([0,0,1],v);u/=np.linalg.norm(u);w=np.cross(v,u);rot=np.stack([u,-w,v],axis=1);p=t@rot
        low=p[:,:,:2].min((0,1));high=p[:,:,:2].max((0,1));x,y,W,H=region
        scale=min(W/(high[0]-low[0]),H/(high[1]-low[1]))
        xy=(p[:,:,:2]-(low+high)/2)*scale+[x+W/2,y+H/2]
        normals=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]);normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1.e-10)
        light=np.array([-.35,-.5,.792]);bright=.57+.43*np.abs(normals@light);rgb=np.uint8(np.clip(col*bright[:,None],0,255))
        for i in np.argsort(p[:,:,2].mean(1)):
            draw.polygon([tuple(pt) for pt in xy[i]],fill=tuple(rgb[i]))
        draw.text((x,y+H+22),title,font=font(26),fill="#19343b")
    panel([1.45,-.85,.65],(90,145,590,535),np.ones(len(tris),dtype=bool),"从叉片到对接面的整条传力路径")
    panel([.5,-.65,1.5],(820,175,675,500),tris[:,:,2].min(1)>47,"端面局部  /  周向三点足台")
    draw.line((65,770,1535,770),fill="#b4c5c5",width=2)
    for x,c,name in [(70,"#99c6c5","一体背座及足台"),(495,"#7996a6","可拆叉片"),(825,"#c6b595","沿用机构及附件")]:
        draw.rectangle((x,800,x+23,823),fill=c);draw.text((x+35,792),name,font=font(22),fill="#19343b")
    img.save(OUT/"foot_views.png")
if __name__=="__main__":
    preview(Path(sys.argv[1]),sorted((OUT.parent/"cad/parts").glob("*.step")))
