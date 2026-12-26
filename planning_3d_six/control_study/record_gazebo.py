#!/usr/bin/env python3
"""Capture a real Gazebo X11 window to MP4 using ffmpeg/x11grab.

This is real GUI recording, not a recreation from /odom trajectory CSV.
Requires a visible Gazebo X11 window on DISPLAY, ffmpeg, xwininfo, and an
X server with screen/window capture support (WSLg setups vary).
"""
import argparse
import csv
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time

TITLE_PATTERN=r'Gazebo|Ignition'


def get_gazebo_window(window_pattern=TITLE_PATTERN, explicit_id=None):
    if not shutil.which('xwininfo'):
        raise RuntimeError('Missing xwininfo. Install: sudo apt install x11-utils')
    if not os.environ.get('DISPLAY'):
        raise RuntimeError('DISPLAY is empty. Open Gazebo GUI from Ubuntu first.')
    if explicit_id is not None:
        ids=[(int(explicit_id,0), 'explicit window id')]
    else:
        p=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True,timeout=8)
        if p.returncode!=0:
            raise RuntimeError('xwininfo failed: '+p.stderr[-600:])
        ids=[]
        for line in p.stdout.splitlines():
            match=re.match(r'\s*(0x[0-9a-f]+)\s+"([^"]+)"',line,re.I)
            if match and re.search(window_pattern,match.group(2),re.I):
                ids.append((int(match.group(1),16),match.group(2)))
    found=[]
    for wid,title in ids:
        p=subprocess.run(['xwininfo','-id',hex(wid)],capture_output=True,text=True,timeout=7)
        if p.returncode!=0:continue
        def extract(expr,default=0):
            m=re.search(expr,p.stdout,re.I)
            return int(m.group(1)) if m else default
        width=extract(r'\bWidth:\s*(\d+)')
        height=extract(r'\bHeight:\s*(\d+)')
        if width<320 or height<220:continue
        if 'Map State: IsUnMapped' in p.stdout:continue
        x=extract(r'Absolute upper-left X:\s*(-?\d+)')
        y=extract(r'Absolute upper-left Y:\s*(-?\d+)')
        found.append(dict(id=wid,title=title,x=x,y=y,width=width,height=height))
    if not found:
        raise RuntimeError('Gazebo X11 window not found. Run: xwininfo -root -tree | grep -i gazebo. '
                           'If necessary pass --video-window-id 0x...; on WSLg use a visible Gazebo GUI.')
    return max(found,key=lambda w:w['width']*w['height'])


class GazeboRecorder:
    def __init__(self,output,case,controller,frame_rate=12,window_pattern=TITLE_PATTERN,
                 window_id=None,max_width=1280):
        self.output=Path(output).expanduser().resolve()
        self.case=case;self.controller=controller
        self.frame_rate=frame_rate;self.window_pattern=window_pattern;self.window_id=window_id
        self.max_width=max_width
        self.process=None
        self.log=self.output.with_suffix('.ffmpeg.log')
        self.window=None

    def start(self,duration=None):
        if not shutil.which('ffmpeg'):
            raise RuntimeError('ffmpeg not installed: sudo apt install ffmpeg')
        self.window=get_gazebo_window(self.window_pattern,self.window_id)
        self.output.parent.mkdir(parents=True,exist_ok=True)
        label=f'{self.case} - {self.controller} - A* reference'
        label=label.replace(':','-').replace("'",'')
        width=min(self.max_width,self.window['width'])
        width=max(2,width-width%2)
        vf=(f'scale={width}:-2:flags=fast_bilinear,'
            'drawbox=x=0:y=0:w=iw:h=44:color=black@0.65:t=fill,'
            f"drawtext=text='{label}':fontcolor=white:fontsize=20:x=12:y=11")
        cmd=['ffmpeg','-nostdin','-y','-hide_banner','-loglevel','warning',
             '-thread_queue_size','512',
             '-f','x11grab','-framerate',str(self.frame_rate),
             '-window_id',str(self.window['id']),'-i',os.environ['DISPLAY'],
             '-vf',vf,'-an','-c:v','libx264','-preset','ultrafast','-crf','27',
             '-pix_fmt','yuv420p','-movflags','+faststart']
        if duration is not None:cmd+=['-t',str(duration)]
        cmd.append(str(self.output))
        self.log_fp=self.log.open('w',encoding='utf8')
        self.log_fp.write('window='+str(self.window)+'\ncommand='+str(cmd)+'\n')
        self.log_fp.flush()
        self.process=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,
                                      stderr=self.log_fp,start_new_session=True)
        time.sleep(1.8)
        if self.process.poll() is not None:
            rc=self.process.returncode
            self.log_fp.flush()
            tail=self.log.read_text(encoding='utf8',errors='replace')[-900:]
            self.log_fp.close()
            raise RuntimeError(f'ffmpeg exited before recording start (code={rc}): {tail}')
        return self

    def check_running(self):
        if self.process is not None and self.process.poll() is not None:
            raise RuntimeError('Gazebo recording exited early; see: '+str(self.log))

    def stop(self):
        if self.process is None:return
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:self.process.wait(timeout=18)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:self.process.wait(timeout=4)
                except subprocess.TimeoutExpired:self.process.kill();self.process.wait()
        self.log_fp.close()
        self.process=None
        if not self.output.exists() or self.output.stat().st_size<8192:
            tail=self.log.read_text(encoding='utf8',errors='replace')[-1200:]
            raise RuntimeError('Video was empty/incomplete; ffmpeg log: '+tail)
        if shutil.which('ffprobe'):
            p=subprocess.run(['ffprobe','-v','error','-select_streams','v:0',
                              '-show_entries','stream=codec_name,width,height',
                              '-of','csv=p=0',str(self.output)],capture_output=True,text=True,timeout=15)
            if p.returncode or not p.stdout.strip():
                raise RuntimeError('ffprobe cannot read recorded MP4: '+str(self.output))
        return self.output


def concatenate_videos(files,output):
    """Use concat demuxer; if encoding parameters changed the four originals remain intact."""
    files=[Path(f).resolve() for f in files]
    if len(files)<2:return None
    output=Path(output).resolve()
    listing=output.with_suffix('.concat.txt')
    # Path quoting for ffmpeg concat files (works with spaces, apostrophes).
    listing.write_text(''.join("file '"+str(p).replace("'", "'\\''")+"'\n" for p in files),encoding='utf8')
    p=subprocess.run(['ffmpeg','-nostdin','-y','-hide_banner','-loglevel','error',
                      '-f','concat','-safe','0','-i',str(listing),'-c','copy',
                      '-movflags','+faststart',str(output)],capture_output=True,text=True,timeout=120)
    if p.returncode!=0 or not output.exists() or output.stat().st_size<8192:
        print('[VIDEO WARN] Merge failed, separate MP4 files remain:',p.stderr[-700:],flush=True)
        return None
    return output


def main():
    ap=argparse.ArgumentParser(description='Check and test Gazebo GUI recording before a 32-trial batch')
    ap.add_argument('--probe',action='store_true')
    ap.add_argument('--test',action='store_true',help='Record a short REAL Gazebo GUI MP4')
    ap.add_argument('--seconds',type=float,default=4.)
    ap.add_argument('--out',default='planning_3d_six/gazebo_video_check.mp4')
    ap.add_argument('--window-pattern',default=TITLE_PATTERN)
    ap.add_argument('--video-window-id',default=None,help='Override X11 Window ID, e.g. 0x3a00003')
    ap.add_argument('--fps',type=int,default=12)
    a=ap.parse_args()
    win=get_gazebo_window(a.window_pattern,a.video_window_id)
    print('[WINDOW]',win,flush=True)
    if a.test:
        rec=GazeboRecorder(a.out,'C05_diagonal','PREVIEW',frame_rate=a.fps,
                           window_pattern=a.window_pattern,window_id=a.video_window_id)
        try:
            rec.start(duration=a.seconds)
            rec.process.wait(timeout=a.seconds+15.)
            video=rec.stop()
        except Exception:
            if rec.process is not None:
                try:rec.stop()
                except Exception:pass
            raise
        print('[VIDEO TEST PASSED]',video,video.stat().st_size,'bytes',flush=True)
        print('Open with: ffplay -autoexit '+str(video),flush=True)
    else:
        print('Run --test for a 4-second real Gazebo GUI video preflight.',flush=True)


if __name__=='__main__':
    main()
