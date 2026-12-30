"""One-command local launcher. No physical ports; UI and simulation are separate processes."""
import argparse,os,signal,subprocess,sys,time,webbrowser
from pathlib import Path

def launch(platform):
    ap=argparse.ArgumentParser(description='CourierDronLab 1.0 ('+platform+'), SIMULATION ONLY')
    ap.add_argument('--backend',choices=['electronics','simple'],default='electronics')
    ap.add_argument('--scenario',help='e.g. scenarios/link_loss.json')
    ap.add_argument('--speed',type=float,default=1)
    ap.add_argument('--duration',type=float)
    ap.add_argument('--mp',action='store_true',help='optional untested Mission Planner display')
    ap.add_argument('--no-browser',action='store_true')
    ap.add_argument('--port',type=int,default=15000)
    ap.add_argument('--http-port',type=int,default=8080)
    a=ap.parse_args();root=Path(__file__).resolve().parents[1]
    sim=[sys.executable,'-m','fpvlab.server','--port',str(a.port),'--speed',str(a.speed),'--backend',a.backend]
    if a.scenario:sim+=['--scenario',a.scenario]
    if a.duration is not None:sim+=['--duration',str(a.duration)]
    if a.mp:sim+=['--mp']
    ui=[sys.executable,'-m','fpvlab.web','--port',str(a.port),'--http-port',str(a.http_port)]
    processes=[]
    try:
        processes.append(subprocess.Popen(sim,cwd=root))
        time.sleep(.3)
        if processes[0].poll() is not None:raise RuntimeError('simulator failed; see error above')
        processes.append(subprocess.Popen(ui,cwd=root))
        time.sleep(.4)
        url='http://127.0.0.1:'+str(a.http_port)
        print('SIMULATION ONLY | '+url+' | Ctrl+C stops both processes',flush=True)
        if not a.no_browser:
            try:
                if platform=='Termux' and shutil_which('termux-open-url'):
                    subprocess.run(['termux-open-url',url],check=False)
                else:webbrowser.open(url)
            except Exception:pass
        while all(x.poll() is None for x in processes):time.sleep(.2)
    except KeyboardInterrupt:pass
    finally:
        for child in reversed(processes):
            if child.poll() is None:
                try:child.send_signal(signal.CTRL_BREAK_EVENT if os.name=='nt' else signal.SIGINT)
                except (OSError,ValueError):child.terminate()
        for child in processes:
            try:child.wait(timeout=3)
            except subprocess.TimeoutExpired:child.kill();child.wait()

def shutil_which(name):
    from shutil import which
    return which(name)
