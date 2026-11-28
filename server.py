from pathlib import Path
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
import argparse,json,threading,time,uuid,webbrowser,subprocess,os
from engine import run
ROOT=Path(__file__).resolve().parent
LOCK=threading.Lock()
class Handler(BaseHTTPRequestHandler):
    def send(self,status,data,kind='application/json; charset=utf-8'):
        raw=data if isinstance(data,bytes) else json.dumps(data,ensure_ascii=False).encode('utf8')
        self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(raw)));self.send_header('Cache-Control','no-store');self.end_headers();self.wfile.write(raw)
    def do_GET(self):
        if self.path=='/api/health':return self.send(200,{'platform':'uav-sim-v3','ready':True})
        files={'/':('index.html','text/html; charset=utf-8'),'/app.js':('app.js','text/javascript; charset=utf-8'),'/style.css':('style.css','text/css; charset=utf-8')}
        if self.path not in files:return self.send(404,{'error':'Not found'})
        file,kind=files[self.path];return self.send(200,(ROOT/file).read_bytes(),kind)
    def do_POST(self):
        if self.path=='/api/shutdown':
            if LOCK.locked():return self.send(409,{'error':'请等待当前计算完成后停止服务'})
            self.send(200,{'stopped':True});threading.Thread(target=self.server.shutdown,daemon=True).start();return
        if self.path!='/api/simulate':return self.send(404,{'error':'Not found'})
        if not LOCK.acquire(blocking=False):return self.send(409,{'error':'已有规划任务正在执行，请稍候'})
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<=16384:raise ValueError('参数数据长度无效')
            cfg=json.loads(self.rfile.read(size));result=run(cfg)
            rid=time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:6];folder=ROOT/'runs'/rid;folder.mkdir(parents=True)
            result['run_id']=rid;(folder/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
            return self.send(200,result)
        except (ValueError,KeyError,TypeError) as e:return self.send(400,{'error':str(e)})
        except Exception as e:
            import traceback;traceback.print_exc();return self.send(500,{'error':'规划或完整性校验未通过：'+str(e)})
        finally:LOCK.release()
    def log_message(self,*args):pass
def open_browser(url):
    for p in [Path(os.environ.get('ProgramFiles(x86)',''))/'Microsoft/Edge/Application/msedge.exe',Path(os.environ.get('ProgramFiles',''))/'Google/Chrome/Application/chrome.exe']:
        if p.is_file():subprocess.Popen([str(p),url]);return
    webbrowser.open(url)
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--port',type=int,default=8765);ap.add_argument('--open',action='store_true');a=ap.parse_args()
    try:server=ThreadingHTTPServer(('127.0.0.1',a.port),Handler)
    except OSError:
        import urllib.request
        try:
            v=json.load(urllib.request.urlopen(f'http://127.0.0.1:{a.port}/api/health',timeout=2))
            if v.get('platform')!='uav-sim-v3':raise ValueError('端口被其他服务占用')
            if a.open:open_browser(f'http://127.0.0.1:{a.port}/')
            raise SystemExit(0)
        except SystemExit:raise
        except Exception:raise SystemExit(f'端口{a.port}不可用，请换用--port参数')
    print(f'URL=http://127.0.0.1:{server.server_port}/',flush=True)
    if a.open:open_browser(f'http://127.0.0.1:{server.server_port}/')
    server.serve_forever()
