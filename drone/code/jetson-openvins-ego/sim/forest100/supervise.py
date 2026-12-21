"""仅管理本次独立 ROS 和软件飞控。正常中断时，飞行脚本先结束，ROS 最后关闭。"""
import os,signal,subprocess as sp,sys,time,json,datetime
from pathlib import Path
out=Path(os.environ['SIMDIR'])
base=Path(__file__).parent
blocked={signal.SIGTERM,signal.SIGHUP,signal.SIGINT}
original=signal.pthread_sigmask(signal.SIG_BLOCK,blocked)
cancel=out/'cancel'
def log(event,**details):
    rec=dict(time=datetime.datetime.now().astimezone().isoformat(timespec='milliseconds'),event=event,**details)
    with (out/'events.jsonl').open('a') as f:print(json.dumps(rec),file=f)
    print('supervisor',rec,flush=True)
def launch(name,args):
    stream=None if name=='flight' else open(out/(name+'.log'),'wb')
    # 父进程同步收信号并记录发送方。子进程使用独立会话及正常信号屏蔽字。
    try:
        proc=sp.Popen(args,stdout=stream,stderr=sp.STDOUT,start_new_session=True,
                      preexec_fn=lambda:signal.pthread_sigmask(signal.SIG_SETMASK,original))
    finally:
        if stream:stream.close()
    log('start',name=name,pid=proc.pid)
    return proc
def stop(name,proc):
    if proc is None:return
    for sig,timeout in [(signal.SIGINT,12),(signal.SIGTERM,5),(signal.SIGKILL,3)]:
        if proc.poll() is not None:break
        log('stop',name=name,pid=proc.pid,signal=int(sig))
        proc.send_signal(sig)
        try:proc.wait(timeout=timeout)
        except sp.TimeoutExpired:pass
    log('exit',name=name,status=proc.poll())
def main():
    master=ros=flight=observer=None
    code=0
    deadline=None
    try:
        master=launch('master',['roscore','-p',sys.argv[1]])
        for i in range(40):
            if master.poll() is not None:raise RuntimeError('roscore startup failed')
            if sp.run(['rosparam','set','/use_sim_time','true'],stdout=sp.DEVNULL,stderr=sp.DEVNULL,timeout=6).returncode==0:break
            time.sleep(.15)
        else:raise RuntimeError('roscore not ready')
        if os.environ.get('FOREST_ODOM')=='assisted':
            observer=launch('observer',[sys.executable,'-B','-u',str(base/'observer.py')])
        ros=launch('launch',['roslaunch',str(out/'sim.launch'),'planning:=true','rviz:=false',
                            'use_fc_center:=true','use_live_params:=true'])
        flight=launch('flight',[sys.executable,'-B','-u',str(base/'fly.py'),sys.argv[2]])
        while flight.poll() is None:
            info=signal.sigtimedwait(blocked,.10)
            if info:
                log('signal',signal=info.si_signo,sender_pid=info.si_pid,sender_uid=info.si_uid)
                if not code:code=128+info.si_signo
            if not code and (master.poll() is not None or ros.poll() is not None
                             or (observer is not None and observer.poll() is not None)):
                log('unexpected_ros_exit',master=master.poll(),launch=ros.poll(),
                    observer=observer.poll() if observer else None)
                code=1
            if code and not deadline:
                cancel.touch()
                log('cancel_requested')
                deadline=time.monotonic()+45
            if deadline and time.monotonic()>deadline:
                log('flight_timeout')
                break
        return code or flight.returncode
    finally:
        stop('flight',flight)
        stop('observer',observer)
        stop('launch',ros)
        stop('master',master)
        log('closed')
if __name__=='__main__':sys.exit(main())
