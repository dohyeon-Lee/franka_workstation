"""Camera and collection status window."""
import argparse
from collections import OrderedDict
import io
import json
import math
from pathlib import Path
import re
import time

import yaml
from connection_status import controller_error




def format_duration(seconds):
    hours,remainder=divmod(max(0,int(seconds)),3600)
    minutes,seconds=divmod(remainder,60)
    return '%02d:%02d:%02d'%(hours,minutes,seconds)


class Progress:
    """Display only facts emitted by the unchanged collector, never fake %s."""
    def __init__(self, existing_episodes=0, existing_success=0, existing_failure=0,
                 existing_success_duration_s=0., fps=15.):
        self.existing = existing_episodes
        self.existing_success=existing_success
        self.existing_failure=existing_failure
        self.existing_success_duration_s=existing_success_duration_s
        self.fps=float(fps)
        self.saved = {}
        self.pending = {}
        self.episode = None
        self.recording = self.saving = self.finalizing = self.finalized = False
        self.frames = 0
        self.started = None
        self.note = 'Connecting...'
        self.error = ''

    @property
    def total(self):
        return self.existing+len(self.saved)

    @property
    def successes(self):
        return self.existing_success+sum(entry['success'] for entry in self.saved.values())

    @property
    def failures(self):
        return self.existing_failure+sum(not entry['success'] for entry in self.saved.values())

    @property
    def success_duration_s(self):
        return self.existing_success_duration_s+sum(
            entry['frames']/self.fps for entry in self.saved.values() if entry['success'])

    def stopped_note(self):
        if self.error and 'Failed to save episode' in self.error:
            return 'Collection stopped. ' + self.error
        for entries, status in ((self.pending, 'saving'), (self.saved, 'saved')):
            if self.episode in entries:
                item = entries[self.episode]
                label = 'Success' if item['success'] else 'Failure'
                note = f"Collection stopped. Episode {self.episode} {status} as {label} ({item['frames']} frames)."
                return note + (' Wait for pending saves before exiting.' if self.pending else '')
        return 'Collection stopped. Check the error below and the session logs.'

    def feed(self, line):
        line = re.sub(r'\x1b\[[0-9;]*[A-Za-z]', '', line)
        match = re.search(r'Recording episode (\d+)\.\.\.', line)
        if match:
            self.episode = int(match[1]);self.recording = True;self.saving = bool(self.pending)
            self.started = time.monotonic();self.note = 'Recording. Press Green or Fail to finish and return HOME.';self.error = ''
        match = re.search(r'Episode (\d+) finished \((success|failure), (\d+) steps\)\. Saving', line)
        if match:
            self.episode = int(match[1]);self.frames = int(match[3])
            self.pending[int(match[1])]={'success':match[2]=='success','frames':int(match[3])}
            self.recording = False;self.saving = True;self.note = 'Saving in the background. Press Record to start the next episode.'
        match = re.search(r'Saved (success|failure) LeRobot episode (\d+) \((\d+) steps\)', line)
        if match:
            if int(match[2])>=self.existing:
                self.saved[int(match[2])] = {'success':match[1]=='success','frames':int(match[3])}
            self.pending.pop(int(match[2]),None)
            self.saving = bool(self.pending)
            if not self.recording:
                self.frames = int(match[3])
                self.note = 'Saving. Ready for the next recording.' if self.saving else 'Saved. Ready for the next recording.'
            self.error = ''
        if 'Finalizing LeRobot dataset' in line:
            self.recording = self.saving = False;self.finalizing = True;self.note = 'Finalizing dataset...'
        if 'Dataset finalized.' in line:
            self.finalizing = False;self.finalized = True;self.note = 'Dataset finalized.'
        if 'Upload dataset ' in line:
            self.note = 'Choose whether to upload in the terminal. Exiting here saves locally only.'
        if 'Failed to save episode' in line or 'Recording not started:' in line:
            self.error = line.strip()
            failed=re.search(r'Failed to save episode (\d+):',line)
            if failed:self.pending.pop(int(failed[1]),None)
            self.saving = bool(self.pending)
        if 'discarding' in line and 'unsaved steps' in line:
            self.recording = False;self.error = 'Recording ended before saving. Unsaved frames were discarded.'
        if 'discarded after tail trim:' in line:
            self.recording=False
            self.note='Episode skipped. No frames remained after trimming.'


class Tail:
    def __init__(self, path):
        self.path = Path(path);self.offset = 0;self.pending = ''

    def lines(self):
        if not self.path.is_file():
            return []
        with self.path.open(errors='replace') as stream:
            stream.seek(self.offset)
            text = self.pending+stream.read()
            self.offset = stream.tell()
        chunks = text.split('\n');self.pending = chunks.pop()
        # input() prompts are not newline terminated.
        if 'Upload dataset ' in self.pending and '[y/N]' in self.pending:
            chunks.append(self.pending);self.pending = ''
        return chunks


class Window:
    def __init__(self, session, preview=False):
        import tkinter as tk
        from tkinter import ttk
        from PIL import Image, ImageTk
        self.tk,self.ttk,self.Image,self.ImageTk = tk,ttk,Image,ImageTk
        self.session = Path(session);self.preview = preview
        self.cfg = yaml.safe_load((self.session/'config.yaml').read_text())
        params = self.cfg['collector'];self.dataset = Path(params['dataset_root'])/params['dataset_name']
        info = self.dataset/'lerobot/meta/info.json'
        existing = json.loads(info.read_text()).get('total_episodes',0) if info.is_file() else 0
        history_path=self.session/'dataset_totals.json'
        history=json.loads(history_path.read_text()) if history_path.is_file() else {}
        self.progress = Progress(history.get('total',existing),history.get('success',0),history.get('failure',0),
                                 history.get('success_duration_s',0.),fps=params['fps'])
        self.tail = Tail(self.session/'collector.log')
        self.images = {};self.photos = {};self.received = {};self.rendered = {}
        self.image_stamps={};self.packets=OrderedDict();self.overlay=None;self.overlay_captions={}
        overlay=self.cfg.get('ui',{}).get('eef_overlay',{})
        if overlay.get('enabled',False):
            from overlay import EefOverlay
            self.overlay=EefOverlay(overlay)
            (self.session/'ui_overlay.json').write_text(json.dumps(self.overlay.describe(),indent=2)+'\n')
        self.node = self.ros = None;self.exit_sent = False;self.close_scheduled = False
        self.pressed={};self.last_button='No buttons pressed yet.'
        from button_guard import ButtonGuard
        self.input_guard=ButtonGuard()
        self.root = tk.Tk();self.root.title(self.cfg.get('ui',{}).get('title','Demo Collection'))
        self.root.geometry('1280x860');self.root.minsize(920,680)
        self.root.attributes('-fullscreen',True)
        self.root.bind('<Escape>',lambda event:self.root.attributes('-fullscreen',False))
        self.root.configure(bg='#f3f5f7')
        style = ttk.Style(self.root);style.theme_use('clam')
        style.configure('TFrame',background='#f3f5f7')
        style.configure('TLabel',background='#f3f5f7',foreground='#17212b',font=('DejaVu Sans',11))
        style.configure('Title.TLabel',font=('DejaVu Sans',20,'bold'))
        style.configure('Small.TLabel',font=('DejaVu Sans',10),foreground='#607080')
        style.configure('Value.TLabel',font=('DejaVu Sans',17,'bold'))
        style.configure('TButton',font=('DejaVu Sans',12),padding=(18,12))
        style.configure('TRadiobutton',background='#f3f5f7',font=('DejaVu Sans',11))
        body=ttk.Frame(self.root,padding=24);body.pack(fill='both',expand=True)
        top=ttk.Frame(body);top.pack(fill='x')
        ttk.Label(top,text='Demo Collection',style='Title.TLabel').pack(side='left')
        self.phase=ttk.Label(top,text='Connecting',style='Value.TLabel');self.phase.pack(side='right')
        trim=float(self.cfg.get('saving',{}).get('trim_tail_s',0.))
        ttk.Label(top,text=params['dataset_name'],font=('DejaVu Sans',13,'bold'),
                  foreground='#12664f').pack(side='left',padx=20)
        instruction = ttk.Label(body,text=params.get('language_instruction',''),justify='left')
        instruction.pack(anchor='w',pady=(5,0))
        body.bind('<Configure>',lambda e:instruction.configure(wraplength=max(300,e.width-50)))
        caption=str(params['fps'])+' FPS'
        if params.get('record_camera_extrinsics', True) is False:
            caption += '  -  Uncalibrated cameras / EEF overlay off'
        if trim:caption+='  -  Trim last %g s from each saved episode'%trim
        ttk.Label(body,text=caption,style='Small.TLabel').pack(anchor='w',pady=(4,16))
        views=ttk.Frame(body);views.pack(fill='both',expand=True)
        self.panels={};self.camera_labels={}
        for i,(key,title) in enumerate([('wrist_left','Wrist camera'),('side_view_1_left','External camera')]):
            views.columnconfigure(i,weight=1,uniform='camera')
            frame=ttk.Frame(views,padding=(0 if i==0 else 8,0,8 if i==0 else 0,0));frame.grid(row=0,column=i,sticky='nsew')
            ttk.Label(frame,text=title,font=('DejaVu Sans',12,'bold')).pack(anchor='w',pady=(0,8))
            image=tk.Label(frame,text='Waiting for camera',bg='#17212b',fg='#dce4ec',
                           font=('DejaVu Sans',13),width=1,height=1)
            image.pack(fill='both',expand=True);self.panels[key]=image
            label=ttk.Label(frame,text='Waiting for video',style='Small.TLabel');label.pack(anchor='w',pady=6);self.camera_labels[key]=label
        views.rowconfigure(0,weight=1)
        cards=ttk.Frame(body);cards.pack(fill='x',pady=(20,12))
        self.values={}
        for title,key in [('Following','following'),('Recording / saving','recording'),('Saved episodes','saved'),('This session','session')]:
            card=ttk.Frame(cards,padding=(0,0,32,0));card.pack(side='left',fill='x',expand=True)
            ttk.Label(card,text=title,style='Small.TLabel').pack(anchor='w')
            label=ttk.Label(card,text='-',style='Value.TLabel');label.pack(anchor='w');self.values[key]=label
            if key=='saved':
                self.outcome_counts=ttk.Label(card,text='Success 0 - Failure 0',style='Small.TLabel')
                self.outcome_counts.pack(anchor='w')
                self.success_duration=ttk.Label(card,text='Success time 00:00:00',style='Small.TLabel')
                self.success_duration.pack(anchor='w')
        alignment=ttk.Frame(body);alignment.pack(fill='x',pady=(0,12))
        self.alignment_caption=ttk.Label(alignment,text='Joint alignment - Waiting for connection',style='Small.TLabel')
        self.alignment_caption.pack(anchor='w',pady=(0,5))
        joint_row=ttk.Frame(alignment);joint_row.pack(fill='x')
        self.joint_badges=[]
        for i in range(7):
            joint_row.columnconfigure(i,weight=1,uniform='joint')
            badge=tk.Label(joint_row,text='J%d\n-'%(i+1),bg='#e2e8ee',fg='#607080',
                           font=('DejaVu Sans',11,'bold'),padx=4,pady=4)
            badge.grid(row=0,column=i,sticky='ew',padx=(0,6 if i<6 else 0))
            self.joint_badges.append(badge)
        buttons=ttk.Frame(body);buttons.pack(fill='x',pady=(0,12));self.button_badges={}
        for key,text in [('record','RECORD / FOLLOW'),('success','GREEN / SUCCESS'),('failed','FAIL')]:
            badge=tk.Label(buttons,text=text,padx=14,pady=7,bg='#e2e8ee',fg='#405060',font=('DejaVu Sans',11,'bold'))
            badge.pack(side='left',padx=(0,10));self.button_badges[key]=badge
        self.last_button_label=ttk.Label(buttons,text=self.last_button,style='Small.TLabel');self.last_button_label.pack(side='left',padx=8)
        self.control_value=ttk.Label(body,text='Connecting controls',style='Small.TLabel')
        self.control_value.pack(anchor='w',pady=(0,10))
        from connection_status import read_wrist_camera_outcome
        self.wrist_camera_outcome=tk.StringVar(value=read_wrist_camera_outcome(
            self.session,self.cfg.get('saving',{}).get('wrist_camera_error_outcome','failure')))
        outcomes=ttk.Frame(body);outcomes.pack(fill='x',pady=(0,10))
        ttk.Label(outcomes,text='If the wrist camera fails while recording',style='Small.TLabel').pack(side='left',padx=(0,12))
        for text,value in [('Save as success','success'),('Save as failure','failure')]:
            ttk.Radiobutton(outcomes,text=text,value=value,variable=self.wrist_camera_outcome,
                            command=self.set_wrist_camera_outcome).pack(side='left',padx=(0,16))
        self.bar=ttk.Progressbar(body,mode='indeterminate');self.bar.pack(fill='x',pady=(0,8));self.busy=False
        self.note=ttk.Label(body,text='',wraplength=1180);self.note.pack(anchor='w')
        self.error=ttk.Label(body,text='',foreground='#b42318',wraplength=1180);self.error.pack(anchor='w',pady=4)
        bottom=ttk.Frame(body);bottom.pack(fill='x',pady=(12,0))
        ttk.Label(bottom,text='Record starts tracking and recording. Press again to mark failure.',style='Small.TLabel').pack(side='left')
        self.button=ttk.Button(bottom,text='Save locally and exit',command=self.request_exit);self.button.pack(side='right')
        ttk.Label(body,text='Enter exits. Pressing Enter during recording discards unsaved frames.',style='Small.TLabel').pack(anchor='w',pady=(8,0))
        ttk.Label(body,text='Save location  '+str(self.dataset),style='Small.TLabel',wraplength=1180).pack(anchor='w',pady=(4,0))
        self.root.protocol('WM_DELETE_WINDOW',self.request_exit)
        if not preview:
            self.start_ros()
        else:
            self.preview_frames()
        self.tick()

    def set_wrist_camera_outcome(self):
        from connection_status import write_wrist_camera_outcome
        try:write_wrist_camera_outcome(self.session,self.wrist_camera_outcome.get())
        except OSError as exc:self.error.configure(text='Could not set wrist camera error outcome. '+str(exc))

    def start_ros(self):
        import rclpy
        from rclpy.qos import QoSProfile,ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import Bool,Float64MultiArray,String
        self.ros=rclpy;rclpy.init(args=[])
        self.node=rclpy.create_node('franka_lab_collection_viewer')
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        base=yaml.safe_load(Path(self.cfg['pipeline']['collector_config']).read_text())['lerobot_dataset_collector']['ros__parameters']
        base.update(self.cfg['collector'])
        for topic in base['camera_topics']:
            key=topic.split('/camera/',1)[1].split('/',1)[0]
            def callback(msg,key=key):
                self.images[key]=bytes(msg.data);self.received[key]=time.monotonic()
                self.image_stamps[key]=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            self.node.create_subscription(CompressedImage,topic,callback,qos)
        for key in self.button_badges:
            def button(msg,key=key):
                for accepted,_ in self.input_guard.receive(key,msg.data):
                    self.show_button(accepted)
            self.node.create_subscription(Bool,'/gello/switch/'+key,button,10)
        self.node.create_subscription(Float64MultiArray,'/gello/joint_command',
                                      lambda msg:self.received.update(gello=time.monotonic()),qos)
        if self.overlay is not None:
            def metadata(msg):
                try:
                    packet=json.loads(msg.data);stamp=int(packet['stamp_ns'])
                    self.packets[stamp]=packet
                    while len(self.packets)>60:self.packets.popitem(last=False)
                except (ValueError,KeyError,TypeError):pass
            self.node.create_subscription(String,base['camera_metadata_topic'],metadata,10)

    def preview_frames(self):
        from PIL import ImageDraw
        for i,key in enumerate(self.panels):
            img=self.Image.new('RGB',(960,540),'#d9e2e8');draw=ImageDraw.Draw(img)
            for x in range(0,960,60):draw.line((x,0,x,540),fill='#cad5df')
            for y in range(0,540,60):draw.line((0,y,960,y),fill='#cad5df')
            draw.rectangle((220+i*100,160,470+i*100,390),fill='#52796f',outline='#263d36',width=4)
            draw.text((24,24),'PREVIEW / simulated camera',fill='#17212b')
            data=io.BytesIO();img.save(data,format='JPEG');self.images[key]=data.getvalue();self.received[key]=time.monotonic()

    def request_exit(self):
        state_path=self.session/'ui_state.json'
        state=json.loads(state_path.read_text()) if state_path.is_file() else {}
        if state.get('phase')=='error':
            self.root.destroy();return
        if self.progress.recording:
            self.progress.error='Recording in progress. Press Green or Fail to save the episode before exiting.'
            self.error.configure(text=self.progress.error)
            return
        if self.exit_sent:return
        self.exit_sent=True
        (self.session/'ui_exit.request').write_text('local_only\n')
        self.button.configure(state='disabled',text='Exiting...')
        self.note.configure(text='Waiting for saves and dataset finalization.')




    def show_button(self,key):
        self.pressed[key]=time.monotonic()
        name={'record':'RECORD','success':'GREEN','failed':'FAIL'}[key]
        self.last_button=time.strftime('%H:%M:%S')+'  '+name+' pressed'

    def update_joint_alignment(self,flow,phase,status):
        pending = status.get('j2_pending', False)
        packet=flow.get('joint_alignment',{})
        differences=packet.get('differences_rad',[])
        limit=packet.get('limit_rad',0.)
        age=(time.monotonic_ns()-packet.get('monotonic_ns',0))/1e9
        fresh=(packet.get('fresh',False) and 0<=age<=packet.get('max_age_s',0.)
               and len(differences)==7 and math.isfinite(limit) and limit>0
               and all(math.isfinite(v) for v in differences)
               and phase not in ('finalizing','closed','error'))
        outside=[]
        for i,badge in enumerate(self.joint_badges):
            if not fresh:
                badge.configure(text='J%d\n-'%(i+1),bg='#e2e8ee',fg='#607080')
                continue
            if i == 1 and pending:
                delta = status['j2_deg'] - status['j2_home_deg']
                badge.configure(text='J2 HOME\n%+.1f deg' % delta, bg='#fff3bf', fg='#854d0e')
                continue
            aligned=abs(differences[i])<=limit
            if not aligned:outside.append('J%d'%(i+1))
            badge.configure(text='J%d\n%+.1f deg'%(i+1,math.degrees(differences[i])),
                            bg='#d3f9d8' if aligned else '#ffe3e3',
                            fg='#2b8a3e' if aligned else '#c92a2a')
        if not fresh:
            caption='Joint alignment - Waiting for fresh data'
        elif pending:
            caption=(f'Record unavailable: J2 hold engages within +/-{math.degrees(limit):.1f} deg of HOME. '
                     'Other joints show GELLO - Franka.')
        else:
            state=('Align joints  '+', '.join(outside)) if outside else 'All joints aligned'
            if flow.get('phase')=='homing':state='Returning HOME - '+state
            elif flow.get('phase') in ('starting','following'):state='Following - '+state
            elif not outside and flow.get('phase')=='ready':state+=' - Press Record to start'
            caption='%s  /  GELLO - Franka, tolerance +/-%.1f deg'%(state,math.degrees(limit))
        self.alignment_caption.configure(text=caption)

    def tick(self):
        if self.ros is not None and self.ros.ok():
            for _ in range(12):self.ros.spin_once(self.node,timeout_sec=0.)
        for accepted,_ in self.input_guard.drain():self.show_button(accepted)
        for line in self.tail.lines():self.progress.feed(line)
        status_path=self.session/'status.json';status=json.loads(status_path.read_text()) if status_path.is_file() else {}
        state_path=self.session/'ui_state.json';state=json.loads(state_path.read_text()) if state_path.is_file() else {}
        p=self.progress
        phase=state.get('phase','preparing')
        self.phase.configure(text={'preparing':'Connecting','collector_starting':'Starting collector','running':'Ready','finalizing':'Finishing','closed':'Closed','error':'Session error'}.get(phase,phase))
        flow_path=self.session/'episode_flow.json'
        flow=json.loads(flow_path.read_text()) if flow_path.is_file() else {}
        self.update_joint_alignment(flow,phase,status)
        if phase=='running':
            self.phase.configure(text={'waiting':'Starting collector','ready':'Ready','starting':'Starting recording and following',
                'following':'Recording and following','stopping':'Stopping recording and following','homing':'Moving HOME','error':'Session error'}.get(flow.get('phase'),'Preparing'))
        self.control_value.configure(text='Serialization ON - Smoothing ON' if flow else 'Connecting controls')
        self.values['following'].configure(text='ON' if status.get('following') else 'OFF',foreground='#087f5b' if status.get('following') else '#607080')
        if phase == 'error' or flow.get('error'):
            self.control_value.configure(text='Control status unavailable')
            self.values['following'].configure(text='Unknown', foreground='#b42318')
        elapsed=time.monotonic()-p.started if p.recording and p.started is not None else 0.
        text=('%.1f s / %d frames'%(elapsed,flow.get('recorded_steps',0))) if p.recording else ('Saving / queued %d'%len(p.pending) if p.saving else ('Finalizing' if p.finalizing else 'Idle'))
        self.values['recording'].configure(text=text)
        self.values['saved'].configure(text=str(p.total))
        outcomes='Success %d - Failure %d'%(p.successes,p.failures)
        unknown=p.total-p.successes-p.failures
        if unknown:outcomes+=' - Unknown %d'%unknown
        self.outcome_counts.configure(text=outcomes)
        self.success_duration.configure(text='Success time '+format_duration(p.success_duration_s))
        self.values['session'].configure(text=str(len(p.saved))+' saved / pending '+str(len(p.pending)))
        colors={'record':'#1971c2','success':'#087f5b','failed':'#c92a2a'}
        for key,badge in self.button_badges.items():
            active=time.monotonic()-self.pressed.get(key,-1e9)<1.5
            badge.configure(bg=colors[key] if active else '#e2e8ee',fg='white' if active else '#405060')
        self.last_button_label.configure(text=self.last_button)
        busy=p.saving or p.finalizing or phase=='finalizing'
        if busy!=self.busy:
            self.bar.start(12) if busy else self.bar.stop();self.busy=busy
        note='Align GELLO, then press Record to start following and recording.' if phase=='running' and p.episode is None else p.note
        if phase=='running' and status.get('j2_pending'):
            self.phase.configure(text='Align J2')
            note=(f"J2 angle {status['j2_deg']:+.1f} deg. Guide to {status['j2_home_deg']:+.1f} deg "
                  "while supporting GELLO. Torque engages immediately in range.")
        elif phase=='running' and status.get('j2_confirmed') and p.episode is None:
            note='J2 HOME hold ON. Align all joints before pressing Record.'
        if phase=='running' and p.saving and not p.recording:
            capacity=self.cfg.get('saving',{}).get('max_pending_episodes',3)
            enabled=self.cfg.get('saving',{}).get('enabled',True)
            note=('Save queue full. Wait for one episode to finish saving.' if len(p.pending)>=capacity else
                  'Saving in the background. Press Record to start the next episode.') if enabled else 'Wait for saving to finish before recording again.'
        if phase == 'error' or flow.get('error'):
            note = p.stopped_note()
        elif flow.get('phase')=='homing':
            note='Returning HOME. Wait for completion, then align GELLO and press Record.'
        self.note.configure(text=note if not self.exit_sent or phase=='error' or flow.get('error') else 'Finishing pending saves before exit...')
        diagnosis = controller_error(self.session) if flow.get('error') or phase == 'error' else None
        self.error.configure(text=diagnosis or flow.get('error') or state.get('error') or p.error or ('Align the joints before pressing Record to enable following.' if status.get('blocked') else ''))
        if not self.exit_sent:self.button.configure(state='disabled' if p.recording else 'normal')
        for key,panel in self.panels.items():
            now=time.monotonic();received=self.received.get(key)
            if received is None:continue
            age=0. if self.preview else now-received
            self.camera_labels[key].configure(text='Preview' if self.preview else ('Live' if age<1 else 'Signal lost - last frame %.1f s ago'%age))
            if age<1 and key in self.overlay_captions:
                self.camera_labels[key].configure(text=self.overlay_captions[key])
            size=(max(1,panel.winfo_width()),max(1,panel.winfo_height()))
            stamp=self.image_stamps.get(key);packet=self.packets.get(stamp)
            marker=(received,size,stamp if packet else None,age<1.)
            if self.rendered.get(key)!=marker and size[0]>10 and size[1]>10:
                try:
                    img=self.Image.open(io.BytesIO(self.images[key]));native_size=img.size;img.thumbnail(size)
                    if self.overlay is not None and key==self.overlay.camera and age<1.:
                        try:
                            caption=self.overlay.draw(img,packet,native_size)
                        except (ValueError,KeyError,TypeError) as exc:
                            caption='EEF unavailable - '+str(exc)
                        self.overlay_captions[key]=caption
                        self.camera_labels[key].configure(text=caption)
                    photo=self.ImageTk.PhotoImage(img);panel.configure(image=photo,text='');self.photos[key]=photo;self.rendered[key]=marker
                except Exception as exc:self.camera_labels[key].configure(text='Video display error. '+str(exc))
        if phase in ('closed','error') and not self.close_scheduled:
            self.close_scheduled=True
            if phase=='closed':self.root.after(1600,self.root.destroy)
        hz=self.cfg.get('ui',{}).get('refresh_hz',10.)
        self.root.after(max(20,int(1000/hz)),self.tick)

    def run(self):
        try:self.root.mainloop()
        finally:
            if self.node is not None:self.node.destroy_node()
            if self.ros is not None and self.ros.ok():self.ros.shutdown()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--session',required=True,type=Path)
    parser.add_argument('--preview',action='store_true')
    args=parser.parse_args();Window(args.session,preview=args.preview).run()
