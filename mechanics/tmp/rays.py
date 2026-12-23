import numpy as np, struct, sys
def load(p):
    b=open(p,'rb').read(); n=struct.unpack('<I',b[80:84])[0]
    return np.frombuffer(b[84:84+n*50],dtype=np.dtype([('n','<3f4'),('v','<9f4'),('a','<u2')]))['v'].reshape(-1,3,3).astype(float)
def hits(V,o,d):
    o=np.array(o,float); d=np.array(d,float)
    e1=V[:,1]-V[:,0]; e2=V[:,2]-V[:,0]; p=np.cross(d,e2); det=(e1*p).sum(1)
    ok=abs(det)>1e-12; inv=np.where(ok,1/np.where(ok,det,1),0); t0=o-V[:,0]
    u=(t0*p).sum(1)*inv; q=np.cross(t0,e1); v=(q*d).sum(1)*inv; t=(e2*q).sum(1)*inv
    m=ok&(u>=-1e-9)&(v>=-1e-9)&(u+v<=1+1e-9)
    return sorted(set(np.round(t[m],2)))
