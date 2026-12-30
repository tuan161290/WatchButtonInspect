"""A small VNC viewer and the finger at the machine, for remote_test.py (run by remote_test.sh)."""
import socket, struct, zlib, os, time, sys
from subprocess import run
PC1=[57,49,41,33,25,17,9,1,58,50,42,34,26,18,10,2,59,51,43,35,27,19,11,3,60,52,44,36,63,55,47,39,31,23,15,7,62,54,46,38,30,22,14,6,61,53,45,37,29,21,13,5,28,20,12,4]
def des(key, data):
    # independent of the C code: openssl
    k=bytes(int(f'{b:08b}'[::-1],2) for b in key[:8].ljust(8,b'\0'))
    k3=(k*3).hex()
    r=run(['openssl','enc','-des-ede3','-nopad','-K',k3],input=data,capture_output=True)
    assert r.returncode==0 and len(r.stdout)==16, r.stderr
    return r.stdout
class Err(Exception): pass
class Rfb:
    def __init__(s, pw, host='127.0.0.1', ver=b'RFB 003.008\n', enc=(5,0), pf=None):
        s.s=socket.create_connection((host,5900),timeout=10); s.t0=time.time()
        s.banner=s.rd(12); assert s.banner==b'RFB 003.008\n'
        s.s.sendall(ver); minor=int(ver[8:11])
        if minor>=7:
            n=s.rd(1)[0]; types=s.rd(n); assert types==b'\x02',types; s.s.sendall(b'\x02')
        else: assert struct.unpack('>I',s.rd(4))[0]==2
        s.s.sendall(des(pw.encode(),s.rd(16)))
        r=struct.unpack('>I',s.rd(4))[0]
        if r:
            why=s.rd(struct.unpack('>I',s.rd(4))[0]) if minor>=8 else b''
            raise Err(why.decode())
        s.s.sendall(b'\1')
        s.w,s.h=struct.unpack('>HH',s.rd(4)); s.pf=s.rd(16); s.name=s.rd(struct.unpack('>I',s.rd(4))[0])
        s.pf=pf or struct.pack('>BBBBHHHBBB3x',32,24,0,1,255,255,255,16,8,0)
        s.s.sendall(b'\0\0\0\0'+s.pf)
        s.s.sendall(struct.pack('>BBH',2,0,len(enc))+b''.join(struct.pack('>i',e) for e in enc))
        s.bpp=s.pf[0]//8; s.fb=bytearray(s.w*s.h*s.bpp); s.bytes=0; s.updates=0; s.buf=b''; s.pend=False
        s.x=s.y=0
    def rd(s,n):
        b=bytearray()
        while len(b)<n:
            k=s.s.recv(min(65536*4,n-len(b)))
            if not k: raise Err('closed')
            b+=k
        s.bytes=getattr(s,'bytes',0)+n
        return bytes(b)
    def req(s,inc=1,r=None): 
        s.s.sendall(struct.pack('>BBHHHH',3,inc,*(r or (0,0,s.w,s.h)))); s.pend=True
    def update(s,timeout=10):
        s.s.settimeout(timeout); t=s.rd(1)[0]; s.s.settimeout(10); assert t==0,t
        _,n=struct.unpack('>BH',s.rd(3)); s.updates+=1; s.pend=False; B=s.bpp; W=s.w; s.rects=[]
        for _ in range(n):
            x,y,w,h,e=struct.unpack('>HHHHi',s.rd(12)); s.rects.append((x,y,w,h,e)); assert x+w<=s.w and y+h<=s.h and w and h
            if e==0:
                d=s.rd(w*h*B)
                for k in range(h): s.fb[((y+k)*W+x)*B:((y+k)*W+x+w)*B]=d[k*w*B:(k+1)*w*B]
            elif e==5:
                bg=fg=None
                for ty in range(y,y+h,16):
                    for tx in range(x,x+w,16):
                        tw=min(16,x+w-tx); th=min(16,y+h-ty); f=s.rd(1)[0]
                        if f&1:
                            d=s.rd(tw*th*B)
                            for k in range(th): s.fb[((ty+k)*W+tx)*B:((ty+k)*W+tx+tw)*B]=d[k*tw*B:(k+1)*tw*B]
                            bg=fg=None; continue   # strict: colours are not kept over a raw tile
                        if f&2: bg=s.rd(B)
                        if f&4: fg=s.rd(B)
                        assert bg is not None
                        for k in range(th): s.fb[((ty+k)*W+tx)*B:((ty+k)*W+tx+tw)*B]=bg*tw
                        if f&8:
                            for _ in range(s.rd(1)[0]):
                                c=s.rd(B) if f&16 else fg; assert c is not None
                                a,b=s.rd(2); rx,ry,rw,rh=a>>4,a&15,(b>>4)+1,(b&15)+1; assert rx+rw<=tw and ry+rh<=th
                                for k in range(rh): s.fb[((ty+ry+k)*W+tx+rx)*B:((ty+ry+k)*W+tx+rx+rw)*B]=c*rw
            else: raise Err(f'encoding {e}')
    def settle(s,quiet=0.6,limit=15):
        end=time.time()+limit
        while time.time()<end:
            if not s.pend: s.req()
            try: s.update(quiet)
            except (TimeoutError,socket.timeout): return True
        return False
    def ptr(s,x,y,b): s.x,s.y=x,y; s.s.sendall(struct.pack('>BBHH',5,b,x,y))
    def click(s,x,y,hold=0.12): s.ptr(x,y,0); s.ptr(x,y,1); time.sleep(hold); s.ptr(x,y,0); time.sleep(.15)
    def png(s,p):
        assert s.bpp==4; W=s.w; rows=bytearray()
        for y in range(s.h):
            l=s.fb[y*W*4:(y+1)*W*4]; o=bytearray(1+W*3); o[1::3]=l[2::4]; o[2::3]=l[1::4]; o[3::3]=l[0::4]; rows+=o
        c=lambda t,d: struct.pack('>I',len(d))+t+d+struct.pack('>I',zlib.crc32(t+d))
        open(p,'wb').write(b'\x89PNG\r\n\x1a\n'+c(b'IHDR',struct.pack('>IIBBBBB',W,s.h,8,2,0,0,0))+c(b'IDAT',zlib.compress(bytes(rows),6))+c(b'IEND',b''))
    def close(s): s.s.close()
R,W=os.environ.get('R',''),os.environ.get('W','')
def log(): return open(R+'/log',errors='replace').read()
def wait_log(t,limit=25):
    end=time.time()+limit
    while time.time()<end:
        if t in log(): return True
        if not os.path.exists('/proc/'+os.environ['P']): break
        time.sleep(.1)
    raise Err('no '+t+' in log:\n'+log()[-1500:])
def cmd(c):
    n=len(log())
    with open('/run/ehmi.cmd','w') as f: f.write(c+'\n')
    time.sleep(.5); return log()[n:]
_t=None
def touch(x,y,down):   # the machine's own touch: panel is 720x1280, picture turned
    global _t
    if _t is None: _t=os.open(R+'/touch',os.O_WRONLY)
    px,py=TOUCH(x,y); e=lambda t,c,v: struct.pack('<iiHHi',0,0,t,c,v)
    os.write(_t,(e(3,0x35,px)+e(3,0x36,py) if down else b'')+e(3,0x39,1 if down else -1)+e(0,0,0))
TOUCH=lambda x,y:(y,1279-x)   # EHMI_ROTATION 270
ok=bad=0
def check(name,c,extra=''):
    global ok,bad
    ok+=bool(c); bad+=not c; print(('ok   ' if c else 'FAIL ')+name,extra,flush=True)
def done(): print(f'{ok} ok, {bad} failed'); sys.exit(bad>0)

MARK=[0]
def news(n): MARK[0]=n; return [l[5:] for l in log()[n:].splitlines() if l.startswith('REAL ')]
def box(c,rgb,tol=6):   # centre of a filled button of that colour in the dialog area, or None
    c.settle(.35); xs=[];ys=[]
    for y in range(200,690,3):
        for x in range(200,1080,3):
            i=(y*c.w+x)*4; b,g,r=c.fb[i],c.fb[i+1],c.fb[i+2]
            if abs(r-rgb[0])<=tol and abs(g-rgb[1])<=tol and abs(b-rgb[2])<=tol: xs.append(x); ys.append(y)
    return (sum(xs)//len(xs),sum(ys)//len(ys)) if len(xs)>200 else None
def local(x,y,hold=.15): touch(x,y,1); time.sleep(hold); touch(x,y,0); time.sleep(.3)
def start(pw='remote12'):
    wait_log('vnc: on'); time.sleep(1.5); c=Rfb(pw); c.settle(); return c
def rclick(c,x,y,hold=.12,wait=.5):
    n=len(log()); c.click(x,y,hold); time.sleep(wait); return news(n)
def lclick(x,y,hold=.15,wait=.4):
    n=len(log()); local(x,y,hold); time.sleep(wait); return news(n)
