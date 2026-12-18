"""Standard-library managed Unreal listener. No scientific dependencies/UObjects."""
import json
import socket
import threading


class RuntimeListener:
    def __init__(self,on_message,host='127.0.0.1',port=17890,status_provider=None):
        self.on_message=on_message;self.host=host;self.port=port
        self.socket=None;self.client=None;self.thread=None;self.stop_event=threading.Event()
        self.errors=[];self.received=0
        self.status_provider=status_provider or (lambda:{})

    def start(self):
        if self.thread and self.thread.is_alive():return self
        sock=socket.socket(socket.AF_INET,socket.SOCK_STREAM)
        try:
            if hasattr(socket,'SO_EXCLUSIVEADDRUSE'):sock.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
            sock.bind((self.host,self.port));sock.listen(1);sock.settimeout(.2)
        except Exception:
            sock.close();raise
        self.socket=sock;self.port=sock.getsockname()[1];self.stop_event.clear()
        self.thread=threading.Thread(target=self.serve,name='MarineSat runtime listener',daemon=True)
        self.thread.start();return self

    def serve(self):
        while not self.stop_event.is_set():
            try:self.client,_=self.socket.accept()
            except socket.timeout:continue
            except OSError:break
            with self.client as conn:
                conn.settimeout(.2);buffer=b''
                while not self.stop_event.is_set():
                    try:chunk=conn.recv(65536)
                    except socket.timeout:continue
                    except OSError:break
                    if not chunk:break
                    buffer+=chunk
                    if len(buffer)>1048576:
                        self.errors.append('oversized message');break
                    while b'\n' in buffer:
                        line,buffer=buffer.split(b'\n',1)
                        try:
                            data=json.loads(line.decode('utf-8'))
                            if data.get('type')=='marinesat.hello':
                                if data.get('schema_version')!=1:raise ValueError('Unsupported schema')
                                payload=dict(self.status_provider(),type='marinesat.ready',schema_version=1,mode='MANAGED_DEVELOPMENT')
                                conn.sendall((json.dumps(payload)+'\n').encode('utf-8'))
                            elif data.get('type')=='marinesat.status':
                                conn.sendall((json.dumps(dict(self.status_provider(),type='marinesat.status',schema_version=1))+'\n').encode('utf-8'))
                            else:self.on_message(data);self.received+=1
                        except Exception as exc:self.errors.append(str(exc));self.errors[:]=self.errors[-50:]
            self.client=None

    def close(self):
        self.stop_event.set()
        for sock in (self.client,self.socket):
            if sock:
                try:sock.shutdown(socket.SHUT_RDWR)
                except OSError:pass
                sock.close()
        if self.thread and self.thread is not threading.current_thread():self.thread.join(timeout=1)
        self.socket=None


def handshake(sock):
    sock.sendall(b'{"type":"marinesat.hello","schema_version":1}\n')
    response=b''
    while b'\n' not in response:
        chunk=sock.recv(1024)
        if not chunk:raise ConnectionError('Runtime closed during handshake')
        response+=chunk
        if len(response)>4096:raise ConnectionError('Invalid runtime handshake')
    data=json.loads(response.split(b'\n',1)[0])
    if data.get('type')!='marinesat.ready' or data.get('schema_version')!=1:
        raise ConnectionError('Endpoint is not a ready MarineSat runtime')
    return data


def runtime_status(sock):
    sock.sendall(b'{"type":"marinesat.status","schema_version":1}\n')
    response=b''
    while b'\n' not in response:
        chunk=sock.recv(4096)
        if not chunk:raise ConnectionError('Runtime disconnected during visual readiness check')
        response+=chunk
        if len(response)>16384:raise ValueError('Oversized runtime status')
    data=json.loads(response.split(b'\n',1)[0])
    if data.get('type')!='marinesat.status':raise ValueError('Runtime lacks visual readiness protocol; restart required')
    return data
