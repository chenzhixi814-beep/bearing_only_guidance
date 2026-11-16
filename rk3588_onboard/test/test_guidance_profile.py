"""PTY contract: dynamic inventory, protected traffic, unknown intervals, restore all.
No flight device accessed; only standard library and the host compiler are used.
"""
from test_telemetry import *
import tempfile

parent = BASE / '../artifacts/logs' / time.strftime('pty-profile-%Y%m%dT%H%M%S')
parent.mkdir(parents=True)
EXTRA.update({30:39, 147:154, 242:104, 253:83, 246:184})
# Force every serial write into 3-byte chunks, including cleanup frames.
source = parent/'partial.c'
source.write_text('''#define _GNU_SOURCE
#include <dlfcn.h>
#include <unistd.h>
ssize_t write(int fd,const void *p,size_t n){
 ssize_t (*real_write)(int,const void*,size_t)=dlsym(RTLD_NEXT,"write");
 return real_write(fd,p,isatty(fd)&&n>3?3:n);
}
''')
library = parent/'partial.so'
subprocess.run(['cc','-shared','-fPIC',str(source),'-o',str(library),'-ldl'],check=True)
originals = {31:100000,32:0,245:16777217,1:1000000,111:-1,30:66667,147:2000000,242:-1}
ids = parent/'ids.txt'; ids.write_text('242\n')

def run_case(name, readback=False, reject_restore=False, hangup=False):
    current=dict(originals)
    m,s=pty.openpty(); before=termios.tcgetattr(s); directory=parent/name
    mode='guidance-readback' if readback else 'guidance-telemetry'
    inventory=parent/'all.txt' if readback else ids
    if readback: inventory.write_text('\n'.join(map(str,originals))+'\n')
    p=subprocess.Popen([str(EXE), "mavlink",mode,os.ttyname(s),'20','460800',str(directory),str(inventory)],
        stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True,
        env=dict(os.environ,LD_PRELOAD=str(library.resolve())))
    began=time.monotonic();next_rx=began+.1;buf=b'';commands=[];restored=set();signalled=False
    while p.poll() is None:
        now=time.monotonic()
        if now>=next_rx:
            os.write(m,heartbeat())
            # Two discovered periodic streams; protected event and forwarded traffic.
            for mid,size in ((30,28),(147,36),(253,51),(246,38)):
                os.write(m,frame(mid,bytes(size)))
            os.write(m,frame(30,bytes(28),sys=255,comp=190))
            next_rx=now+.2
        if select.select([m],[],[],.005)[0]:
            buf+=os.read(m,4096);parsed,buf=packets(buf)
            for mid,payload in parsed:
                assert mid in (0,76,111),mid
                if mid!=76:continue
                vals=struct.unpack('<7fHBBB',payload.ljust(33,b'\0'))
                cmd,ident,interval=int(vals[7]),int(vals[0]),int(vals[1])
                commands.append((cmd,ident,interval))
                assert ident in originals,commands
                if cmd==510:
                    ack=2 if ident==1 else 0
                    os.write(m,frame(77,struct.pack('<HBBiBB',cmd,ack,0,0,1,191)))
                    if ack==0:os.write(m,frame(244,struct.pack('<iH',current[ident],ident)))
                else:
                    assert not readback
                    assert ident not in (32,245,1),commands
                    restoring=interval==originals[ident]
                    if restoring:restored.add(ident)
                    if not (reject_restore and restoring and ident==30):current[ident]=interval
                    if ident==147 and not restoring:continue # SET may apply despite lost ACK
                    ack=2 if reject_restore and restoring and ident==30 else 0
                    os.write(m,frame(77,struct.pack('<HBBiBB',cmd,ack,0,0,1,191)))
        if (reject_restore or hangup) and now-began>17 and not signalled:
            p.send_signal(signal.SIGHUP if hangup else signal.SIGTERM);signalled=True
        assert now-began<55
    _,err=p.communicate();assert p.returncode==(1 if reject_restore else 0),err
    assert termios.tcgetattr(s)==before
    os.close(m);os.close(s)
    if readback:assert all(c==510 for c,_,_ in commands)
    else:
        assert restored=={31,111,30,147,242},restored
        assert (511,31,10000) in commands and (511,30,-1) in commands
        assert (511,147,-1) in commands
    events=(directory/'events.log').read_text()
    assert ('RESTORE_REQUIRED id=30' in events)==reject_restore
    assert all(f'MANAGED id={i} ' in events for i in originals)
    print('PASS',name,flush=True)

run_case('dynamic-partial-writes')
run_case('independent-readback',readback=True)
run_case('signal-restore-rejected',reject_restore=True)
run_case('ssh-hangup-restores',hangup=True)
print('Evidence:',parent.resolve())
