"""Continuous stereo microphone capture with a mono classifier stream; owns no camera or motor serial port."""
import threading,time,subprocess,re,struct,json,math,os
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
def audio_device():
    result=subprocess.run(["arecord","-l"],capture_output=True,text=True,timeout=3)
    match=re.search(r"card (\d+):.*?device (\d+):",result.stdout)
    return ("hw:"+match[1]+","+match[2]) if match else None
from collections import deque
# The two microphones are wired the opposite way round (the left one feeds the right channel), so swap them here,
# once, for everything downstream: the mono classifier stream, the stereo stream, the direction estimate and the L/R levels.
# Set PAWS_MIC_SWAP=0 in the service environment if the wiring is ever corrected.
SWAP_CHANNELS=os.getenv('PAWS_MIC_SWAP','1').strip().lower() not in ('0','false','no','off','')
def split_stereo(chunk,swap=SWAP_CHANNELS):
    """Interleaved little-endian int32 stereo bytes -> (chunk, left samples, right samples), channels exchanged when swap."""
    samples=struct.unpack('<%di'%(len(chunk)//4),chunk)
    left,right=samples[::2],samples[1::2]
    if swap:
        left,right=right,left
        chunk=struct.pack('<%di'%(len(chunk)//4),*[v for pair in zip(left,right) for v in pair])
    return chunk,left,right
# Both microphones sit side by side facing the same way, so the mono stream the classifier listens to is their average:
# the two hear the same sound, and averaging halves noise that is different on each one.
# PAWS_MIC_MONO=left or right goes back to a single microphone (after the swap above, left means the physical left one).
MONO_SOURCE=os.getenv('PAWS_MIC_MONO','mix').strip().lower()
if MONO_SOURCE not in ('mix','left','right'):MONO_SOURCE='mix'
def make_mono(left,right,source=MONO_SOURCE):
    """Little-endian int32 bytes for the mono stream: both channels averaged, or one of them."""
    samples=left if source=='left' else right if source=='right' else [(a+c)>>1 for a,c in zip(left,right)]
    return struct.pack('<%di'%len(samples),*samples)
class Microphone:
    def __init__(self):
        self.condition=threading.Condition()
        self.chunks=deque(maxlen=200)
        self.sequence=0
        self.channel_rms = [0., 0.]
        self.when=0
        self.device=None
        self.error=None
        threading.Thread(target=self.run,daemon=True).start()
    def run(self):
        while True:
            proc=None
            try:
                self.device=audio_device()
                if not self.device:raise RuntimeError("No microphone capture device")
                proc=subprocess.Popen(["arecord","-q","-D",self.device,"-t","raw","-f","S32_LE","-r","48000","-c","2"],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
                while True:
                    chunk=proc.stdout.read(3840)
                    if not chunk:raise RuntimeError("Microphone capture ended")
                    chunk, left, right = split_stereo(chunk)
                    mono = make_mono(left, right)
                    levels = [math.sqrt(sum(x*x for x in channel) / len(channel)) / 2**31
                              for channel in (left, right)]
                    with self.condition:
                        self.sequence += 1
                        self.chunks.append((self.sequence, mono, chunk))
                        self.channel_rms = levels
                        self.when=time.monotonic()
                        self.error=None
                        self.condition.notify_all()
            except Exception as e:
                self.error=str(e)
                print("Microphone:",e,flush=True)
            finally:
                if proc:
                    proc.terminate()
                    try:proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                    proc.stdout.close()
            time.sleep(2)
    def live(self):
        return time.monotonic()-self.when<2
microphone=Microphone()

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ('/', '/status'):
            data=json.dumps(dict(audio_capturing=microphone.live(),audio_channels=1,audio_mono_source=MONO_SOURCE,audio_channel_swap=SWAP_CHANNELS,audio_capture_channels=2,audio_channel_rms=microphone.channel_rms if microphone.live() else None,audio_sample_rate=48000,audio_format='S32_LE',audio_chunks=microphone.sequence,audio_error=microphone.error)).encode()
            self.send_response(200);self.send_header('Content-Type','application/json');self.send_header('Content-Length',str(len(data)));self.end_headers();self.wfile.write(data)
        elif self.path in ('/audio', '/audio/stereo'):
            stereo = self.path == '/audio/stereo'
            if not microphone.live():self.send_error(503,'Microphone unavailable');return
            self.send_response(200);self.send_header('Content-Type','application/octet-stream');self.send_header('Cache-Control','no-store');self.end_headers()
            cursor=microphone.sequence;self.connection.settimeout(5)
            try:
                while True:
                    with microphone.condition:
                        if not microphone.condition.wait_for(lambda:microphone.sequence>cursor,timeout=3):return
                        chunks=[(seq, raw if stereo else mono) for seq, mono, raw in microphone.chunks if seq>cursor]
                    for seq,data in chunks:self.wfile.write(data);cursor=seq
                    self.wfile.flush()
            except (BrokenPipeError,ConnectionResetError,TimeoutError):pass
        else:self.send_error(404)
    def log_message(self,*args):pass
if __name__=='__main__':ThreadingHTTPServer(('0.0.0.0',8080),Handler).serve_forever()
