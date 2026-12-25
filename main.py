"""Control the MG400 Vision Sorting Cell."""
from copy import deepcopy
from datetime import datetime
import json
from pathlib import Path
import queue
import threading
import time
import traceback
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import cv2
from camera_tools import CameraWorker, ImagePanel, map_pixel, DEFAULTS
from lidar_monitor import DANGER, SAFE, UNKNOWN, WARNING, ZONES, LidarMonitor, Scan
from mg400_core import RealRobot, Runner, MODES, ROLES, record_point, load_project, require_default_frames
from ui_widgets import ScrollableTab, apply_theme, INK, BLUE, GREEN, AMBER, RED, SLATE, SOFT, MUTED, Slider, icon, pill_style
from safety import (DANGER_RANGE, WARNING_RANGE, PicoIndicator, Supervisor, boundaries, clamp,
                    load_settings, save_settings, shape_from_file, LEVEL, RULES, lidar_level)
from zone_editor import ZoneEditor, SensorZone, octagon
import numpy as np
from vision_core import (CONVEYOR_OUTPUTS, END_FOR, OUTPUT_LABELS, StopProgram, condition_result,
                         add_pick_place_route, new_config, validate_config, analyse, SignalPolicy, referenced_signals, execute_pass,
                         save_config, load_config, validate_draft, uses_lidar, uses_sensor, SENSOR_KEY, STABLE_FRAMES)

HERE=Path(__file__).resolve().parent
APP_TITLE = 'MG400 Vision Sorting Cell'
FILE_STEM = 'mg400-vision-sorting-cell'
ZONE_COLOURS = {SAFE: '#d9efdf', WARNING: '#fff0bd', DANGER: '#f5cccc', UNKNOWN: '#e9edf0'}
ZONE_TARGET = 'LiDAR zone'
RUN_TARGET = 'Run requested'
SENSOR_TARGET = 'Distance sensor'
AUTHOR = 'MD KHAIRUL ALOM FARDUSH'
CAMERA_PREFIX = 'Camera: '


def serial_ports():
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [port.device for port in list_ports.comports()]


def put(widget,**options):
    """configure() only what changed; redrawing unchanged widgets on every tick is slow."""
    seen=widget.__dict__.setdefault('_seen',{})
    if any(seen.get(key,put)!=value for key,value in options.items()):
        widget.configure(**options); seen.update(options)


def say(variable,text):
    if variable.get()!=text: variable.set(text)


class Feed:
    """One USB camera: its worker, latest image, stable-signal filter and results."""
    def __init__(self,index):
        self.index=index; self.camera=None; self.frame=None; self.frame_id=0; self.monitoring=False
        self.camera_note='Camera stopped'; self.opened_at=0; self.snapshot_floor=0
        self.policy=SignalPolicy(); self.results={}; self.warning=''; self.analysed=None


def of_feed(name):
    return property(lambda app:getattr(app.feed,name),lambda app,value:setattr(app.feed,name,value))


class VisionPickApp:
    # These belong to the camera shown on screen (self.view).
    camera,frame,frame_id,monitoring,camera_note,opened_at,snapshot_floor,policy,results=(of_feed(name) for name in
        ('camera','frame','frame_id','monitoring','camera_note','opened_at','snapshot_floor','policy','results'))

    @property
    def feed(self):
        if self.view not in self.feeds: self.feeds[self.view]=Feed(self.view)
        return self.feeds[self.view]

    def __init__(self,root):
        self.feeds={}; self.view=0; self.drawn=None; self.shown_rows={}; self.last_status=None
        self.repeat=self.quiet=self.acted=False; self.last_snapshot=None
        root.report_callback_exception=self.unexpected
        self.root=root; self.config=new_config(); self.robot=None; self.camera=None
        self.frame=None; self.frozen=None; self.frame_id=0
        self.sample_xy=None
        self.camera_note='Camera stopped'
        self.lidar = None
        self.lidar_scan = Scan(UNKNOWN, 'Start LiDAR to read the live zones')
        self.lidar_guard = None
        self.snapshot_floor = 0
        self.monitoring=False; self.auto=False; self.busy=False; self.job=False; self.stopping=False
        self.closing=False; self.pause=False; self.runner=None; self.events=queue.Queue()
        self.policy=SignalPolicy(); self.results={}; self.draw_start=None; self.pending_rect=None
        self.passes=0; self.branches=0; self.generation=0; self.logging_error=''
        self.log_path=HERE/'logs'/(FILE_STEM+'-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.jsonl')
        self.supervisor = None
        self.pico = None
        self.safety = load_settings()
        self.view = int(self.safety['camera']) if self.safety['camera'].isdigit() else 0
        apply_theme(root)
        root.title(f'{APP_TITLE} · Created by {AUTHOR}')
        root.geometry(f'{min(1280,root.winfo_screenwidth()-40)}x{min(900,root.winfo_screenheight()-80)}')
        root.minsize(1000,600); root.columnconfigure(0,weight=1); root.rowconfigure(1,weight=1)
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.ip=tk.StringVar(value=self.safety['ip'])
        self.camera_index=tk.StringVar(value=self.safety['camera']); self.verified=tk.BooleanVar(value=False)
        self.status=tk.StringVar(); self.notice=tk.StringVar(value='Connect the MG400. Start the USB camera for programs that use camera signals.')
        self.robot_mode_text = tk.StringVar(value='Robot disconnected')
        self.robot_frames_text = tk.StringVar(value='User Frame —  |  Tool Frame —')
        head=ttk.Frame(root,padding=(16,8,16,2)); head.grid(row=0,column=0,sticky='ew')
        top=ttk.Frame(head); top.pack(fill='x')
        ttk.Label(top,text='MG400 Vision Sorting Cell',font=('Segoe UI',15,'bold')).pack(side='left')
        ttk.Label(top,text='by '+AUTHOR,foreground=BLUE,font=('Segoe UI',9,'bold')).pack(side='left',padx=10)
        for text,fn in [('Export log',self.export_log),('Open',self.load),('Save',self.save)]:
            self.button(top,text,fn).pack(side='right',padx=(6,0))
        self.banner=ttk.Label(head,style=pill_style('Banner',SLATE),anchor='w',justify='left')
        self.banner.pack(fill='x',pady=(6,4))
        self.global_bar=ttk.Frame(head); self.global_bar.pack(fill='x')
        for attr,text,fn,style in (('global_start','▶  Start program',self.start,'Start.TButton'),
                ('global_stop','■  Stop program',lambda:self.halt('Stopped by operator'),'Stop.TButton'),
                ('global_pause','Finish pass',self.pause_after,'TButton'),('global_live','Return to live',self.unfreeze,'TButton')):
            button=self.button(self.global_bar,text,fn); button.configure(style=style); button.pack(side='left',padx=(0,8))
            setattr(self,attr,button)
        ttk.Checkbutton(self.global_bar,text='I checked the station, paths, sensors and I/O',variable=self.verified).pack(side='left',padx=8)
        info=ttk.Frame(head); info.pack(fill='x',pady=(5,0))
        chips=ttk.Frame(info); chips.pack(side='right')
        self.hint=tk.StringVar()
        ttk.Label(info,textvariable=self.hint,foreground=BLUE,font=('Segoe UI',10,'bold')).pack(side='left')
        self.chips={}
        for name in ('Robot','Camera','LiDAR','Pico','Sensor'):
            self.chips[name]=ttk.Label(chips,text=name,style=pill_style('Chip',SLATE)); self.chips[name].pack(side='left',padx=(4,0))
        self.camera_warning=tk.StringVar(value='')
        self.camera_warning_label=ttk.Label(head,textvariable=self.camera_warning,foreground='#9a4200',wraplength=730)
        self.camera_warning_label.pack(anchor='w')
        body=ttk.Frame(root); body.grid(row=1,column=0,sticky='nsew')
        nav=tk.Frame(body,bg=SOFT); nav.pack(side='left',fill='y')
        self.nav_icons={(name,on):icon(root,name,on) for name in ('1','2','3','4','5','done','lidar','beam','?') for on in (False,True)}
        self.nav_buttons={}
        ttk.Style(root).layout('Side.TNotebook.Tab',[])
        self.tabs=ttk.Notebook(body,style='Side.TNotebook'); self.tabs.pack(side='left',fill='both',expand=True,padx=8)
        self.views={}
        for key,title in [('setup','Setup'),('camera','Camera and signals'),('points','Teach points'),('program','Logic'),('run','Run'),('lidar','LiDAR zone'),('sensor','Sensor zone'),('help','Help')]:
            view=ScrollableTab(self.tabs); self.tabs.add(view,text=title); self.views[key]=view.content
            button=ttk.Button(nav,text='  '+title,style='Nav.TButton',width=19,compound='left',command=lambda v=view:self.tabs.select(v))
            button.pack(fill='x',padx=8,pady=1); self.nav_buttons[key]=(view,button)
        self.tabs.bind('<<NotebookTabChanged>>',lambda e:self.update_nav())
        tk.Label(nav,text='Created by\n'+AUTHOR,bg=SOFT,fg=MUTED,justify='left',anchor='w',
                 font=('Segoe UI',8,'bold')).pack(side='bottom',fill='x',padx=14,pady=6)
        self.build_setup(); self.build_camera(); self.build_points(); self.build_program(); self.build_run(); self.build_lidar(); self.build_sensor_page(); self.build_help()
        for tree in (self.program_tree,self.point_tree):
            bar=ttk.Scrollbar(tree,command=tree.yview); tree.configure(yscrollcommand=bar.set)
            bar.place(relx=1,rely=0,relheight=1,anchor='ne')
        footer=ttk.Frame(root,padding=(14,4)); footer.grid(row=2,column=0,sticky='ew')
        self.notice_label=ttk.Label(footer,textvariable=self.notice,wraplength=1050); self.notice_label.pack(anchor='w')
        ttk.Label(footer,text='Application stop only; use the physical E-stop for emergencies. Faults do not deliberately release vacuum.').pack(anchor='w')
        root.bind('<Configure>',self.resize_labels)
        self.restore(); self.refresh(); self.sync_global_controls(); self.after=root.after(80,self.tick)

    def resize_labels(self,event):
        if event.widget is self.root:
            for label in (self.notice_label,self.camera_warning_label):
                label.configure(wraplength=max(300,event.width-30))

    def sync_global_controls(self):
        running=self.auto or self.busy
        put(self.global_start,state='disabled' if running or self.job or self.stopping or self.closing else 'normal')
        put(self.global_pause,state='normal' if running else 'disabled')
        put(self.global_live,state='normal' if self.frozen is not None and not (running or self.job or self.stopping) else 'disabled')
        for var,label in self.camera_lines:
            feed=self.feeds.get(int(var.get())) if var.get().isdigit() else None
            on=bool(feed and feed.monitoring)
            put(label,text='off' if not on else 'live' if feed.frame is not None else 'starting...')
            put(label.combo,state='disabled' if on else 'normal')  # a running camera keeps its number
        for scale in (self.danger_scale,self.warning_scale):
            put(scale,state='disabled' if running or self.safety['shape'] else 'normal')
        for widget in (*self.rule_widgets,*self.sensor_widgets):
            put(widget,state='disabled' if running else 'normal')
        if self.editor.locked!=running:
            self.editor.locked=running; self.editor.redraw()

    def update_nav(self):
        status=self.last_status
        done={'setup':status is not None and status['mode'] not in (1,2,4,9),'camera':bool(self.config['areas']),
              'points':bool(self.config['robot']['points']),'program':bool(self.config['program']),'run':self.passes>0}
        for step,(key,(view,button)) in enumerate(self.nav_buttons.items(),1):
            name={'lidar':'lidar','sensor':'beam','help':'?'}.get(key) or ('done' if done[key] else str(step))
            on=str(view)==self.tabs.select()
            put(button,image=self.nav_icons[name,on],style='NavOn.TButton' if on else 'Nav.TButton')

    def unexpected(self,kind,error,trace):
        traceback.print_exception(kind,error,trace)
        self.notice.set(f'Unexpected problem: {error}')
    def button(self,parent,text,fn): return ttk.Button(parent,text=text,command=lambda:self.safe(fn))
    def combo(self,parent,var,values,width=24): return ttk.Combobox(parent,textvariable=var,values=values,width=width,state='readonly')
    def safe(self,fn):
        try: fn()
        except Exception as e:
            text = str(e)
            if text.startswith(('invalid literal', 'could not convert')):
                text = 'Enter a number in that field (for example 5 or 0.3).'
            self.warn(text)
    def warn(self,text):
        self.notice.set(text)
        messagebox.showwarning(APP_TITLE,text,parent=self.root)
    def editable(self):
        if self.auto or self.busy or self.job or self.stopping or self.closing:
            raise ValueError('Finish or stop the current operation before editing.')
    def invalidate(self):
        self.verified.set(False); self.reset_signals(); self.autosave()
    def autosave(self):
        try:
            (HERE/'last_project.json').write_text(json.dumps(self.config,allow_nan=False),encoding='utf-8')
        except (OSError,ValueError) as error:
            self.notice.set(f'Auto-save failed: {error}')
    def restore(self):
        path=HERE/'last_project.json'
        if not path.exists(): return
        try:
            self.config=load_config(path); self.notice.set('Your last project was restored.')
        except Exception as error:
            path.replace(path.with_suffix('.bad.json'))
            self.notice.set(f'Could not restore the last project (kept as last_project.bad.json): {error}')
    def log(self,text,**data):
        try:
            self.log_path.parent.mkdir(parents=True,exist_ok=True)
            with self.log_path.open('a',encoding='utf-8') as f: f.write(json.dumps(dict(time=datetime.now().astimezone().isoformat(),text=text,**data),allow_nan=False)+'\n')
        except OSError as e: self.logging_error=str(e)
    def background(self,fn,kind):
        self.editable(); self.job=True
        def work():
            try: self.events.put((kind,fn(),None))
            except Exception as e: self.events.put((kind,None,str(e)))
        threading.Thread(target=work,daemon=True).start()

    def build_camera(self):
        p=self.views['camera']
        row=ttk.Frame(p); row.pack(anchor='w',pady=(0,4))
        ttk.Label(row,text='Show camera').pack(side='left')
        box=ttk.Combobox(row,textvariable=self.camera_index,width=4,state='readonly')
        box.configure(postcommand=lambda:box.configure(values=self.camera_numbers())); box.pack(side='left',padx=4)
        box.bind('<<ComboboxSelected>>',lambda e:self.safe(lambda:self.show_camera(self.camera_index.get())))
        ttk.Label(row,text='New signals belong to the camera shown here. Add cameras on Setup.').pack(side='left',padx=8)
        ttk.Label(p,text='Put a part in place and drag a box on it in the image. The colour settings fill in; type a name and click Add signal.').pack(anchor='w')
        row=ttk.Frame(p); row.pack(fill='x')
        self.live=ImagePanel(row,'Drag a box on a part (hover shows its colour)'); self.live.pack(side='left',fill='both',expand=True)
        self.mask=ImagePanel(row,'Selected area RGB mask'); self.mask.pack(side='left',fill='both',expand=True)
        self.live.canvas.bind('<ButtonPress-1>',self.draw_begin); self.live.canvas.bind('<B1-Motion>',self.draw_move); self.live.canvas.bind('<ButtonRelease-1>',self.draw_end)
        for event in ('<Motion>','<ButtonPress-1>','<B1-Motion>'):
            self.live.canvas.bind(event,self.sample_event,add='+')
        self.sample_text=tk.StringVar(value='Hover over the image to read pixel (x, y) and RGB values.')
        ttk.Label(p,textvariable=self.sample_text,foreground='#005c78').pack(anchor='w',pady=3)
        row=ttk.Frame(p); row.pack(fill='x',pady=4)
        self.button(row,'Freeze for drawing',self.freeze).pack(side='left'); self.button(row,'Return to live',self.unfreeze).pack(side='left',padx=3)
        self.live.canvas.configure(height=300); self.mask.canvas.configure(height=300,background='#94a3b8')
        holder=ttk.Frame(p); holder.pack(fill='x')
        self.area_tree=ttk.Treeview(holder,columns=('camera','rect','count','threshold','signal'),show='tree headings',height=8)
        bar=ttk.Scrollbar(holder,command=self.area_tree.yview); self.area_tree.configure(yscrollcommand=bar.set); bar.pack(side='right',fill='y')
        self.area_tree.heading('#0',text='Signal name'); self.area_tree.column('#0',width=130)
        for col in ('camera','rect','count','threshold','signal'): self.area_tree.heading(col,text=col.title()); self.area_tree.column(col,width=80 if col=='camera' else 125)
        self.area_tree.pack(fill='x'); self.area_tree.bind('<<TreeviewSelect>>',lambda e:self.select_area())
        row=ttk.Frame(p); row.pack(fill='x',pady=4)
        self.area_name=tk.StringVar(value='Area1'); self.minimum=tk.StringVar(value='100')
        ttk.Label(row,text='Signal name').pack(side='left'); ttk.Entry(row,textvariable=self.area_name,width=18).pack(side='left')
        ttk.Label(row,text='Minimum matching pixels').pack(side='left',padx=6); ttk.Entry(row,textvariable=self.minimum,width=8).pack(side='left')
        self.rgb={k:tk.StringVar(value=str(v)) for k,v in DEFAULTS.items()}
        row=ttk.Frame(p); row.pack(fill='x')
        for colour in 'rgb':
            ttk.Label(row,text=colour.upper()+' min / max').pack(side='left',padx=(8,2))
            for bound in ('min','max'): ttk.Entry(row,textvariable=self.rgb[colour+'_'+bound],width=5).pack(side='left')
        row=ttk.Frame(p); row.pack(fill='x',pady=5)
        for text,fn in [('Add signal',self.add_area),('Update selected',self.update_area),('Delete selected',self.delete_area)]: self.button(row,text,fn).pack(side='left',padx=3)
        ttk.Label(p,text=f'Overlapping areas are independent. Drawn bounds use original image pixels. A signal needs {STABLE_FRAMES} consecutive frames with the same result.').pack(anchor='w')

    def build_points(self):
        p=self.views['points']; row=ttk.Frame(p); row.pack(fill='x')
        self.point_name=tk.StringVar(value='Point1'); ttk.Entry(row,textvariable=self.point_name,width=22).pack(side='left')
        for text,fn in [('Record current TCP',self.record),('Rename selected',self.rename_point),('Delete selected',self.delete_point),('Import taught points',self.import_points),('New empty project',self.new_project)]: self.button(row,text,fn).pack(side='left',padx=3)
        self.point_tree=ttk.Treeview(p,columns=('pose','origin'),show='tree headings',height=10)
        self.point_tree.heading('#0',text='Name'); self.point_tree.heading('pose',text='X, Y, Z mm / R degrees'); self.point_tree.heading('origin',text='Origin')
        self.point_tree.pack(fill='x',pady=5)
        ttk.Label(p,text='Teach points with your own names for pickup, drop and approach movements. Plan a clear path from the current robot position.').pack(anchor='w',pady=5)
        row=ttk.Frame(p); row.pack(fill='x'); self.settings={}
        for key,label in [('speed','Speed % (1–20)'),('vacuum_on','DO1 active level'),('pressure_on','DO2 active level')]:
            self.settings[key]=tk.StringVar(); ttk.Label(row,text=label).pack(side='left',padx=4); ttk.Entry(row,textvariable=self.settings[key],width=5).pack(side='left')
        self.button(row,'Apply settings',self.apply_settings).pack(side='left')
        panel = ttk.LabelFrame(p, text='Conveyor output test', padding=6)
        panel.pack(fill='x', pady=8)
        for channel, label in CONVEYOR_OUTPUTS.items():
            row = ttk.Frame(panel)
            row.pack(fill='x')
            ttk.Label(row, text=label, width=34).pack(side='left')
            for level, state in ((0, 'Low'), (1, 'High')):
                self.button(row, state, lambda ch=channel, value=level: self.test_output(ch, value)).pack(side='left', padx=2)
        ttk.Label(panel, text='Use a test load first. Verify the signal levels and stop the belt before changing direction.').pack(anchor='w', pady=(4, 0))

    def build_program(self):
        p = self.views['program']
        self.logic_signals = tk.StringVar()
        ttk.Label(p, textvariable=self.logic_signals, foreground='#005c78', wraplength=680).pack(anchor='w', pady=4)
        row = ttk.Frame(p); row.pack(fill='x', pady=(0, 5))
        self.route_button = self.button(row, 'Add pick and place', self.pick_place_dialog)
        self.route_button.pack(side='left', padx=2)
        ttk.Label(row, text='Assign a camera signal to a pickup and a destination.').pack(side='left', padx=6)
        row=ttk.Frame(p); row.pack(fill='x')
        self.kind=tk.StringVar(value='If')
        actions = ('MoveJ', 'MoveL', 'DO', 'Wait', 'If', 'EndIf', 'Repeat', 'EndRepeat', 'While', 'EndWhile',
                   'Set speed', 'Stop program')
        self.action_combo=self.combo(row,self.kind,actions,13); self.action_combo.pack(side='left')
        self.target=tk.StringVar(); self.target_combo=self.combo(row,self.target,[],36); self.target_combo.pack(side='left',padx=3)
        self.value=tk.StringVar(value='1')
        self.value_label = tk.StringVar(value='Value')
        ttk.Label(row,textvariable=self.value_label).pack(side='left')
        self.value_combo = ttk.Combobox(row, textvariable=self.value, width=10)
        self.value_combo.pack(side='left', padx=3)
        self.kind.trace_add('write',lambda *a:self.action_fields())
        self.target.trace_add('write', lambda *_: self.value_fields())
        ttk.Label(p,text='If and While read camera signals. Set speed uses a percentage of base speed.').pack(anchor='w',pady=4)
        row=ttk.Frame(p); row.pack(fill='x')
        for text,fn in [('Add',self.add_step),('Update selected',self.update_step),('Duplicate',self.duplicate_step),('Delete',self.delete_step),('Move up',lambda:self.reorder(-1)),('Move down',lambda:self.reorder(1)),('Check program',self.check_program)]: self.button(row,text,fn).pack(side='left',padx=2)
        self.program_tree=ttk.Treeview(p,columns=('action','details'),show='headings',height=16)
        self.program_tree.heading('action',text='Step / Action'); self.program_tree.column('action',width=250)
        self.program_tree.heading('details',text='Details'); self.program_tree.pack(fill='x',pady=5)
        self.program_tree.bind('<<TreeviewSelect>>',lambda e:self.select_step())
        ttk.Label(p,text='Adding If, Repeat or While also adds its End row (EndWhile is always the last row). LiDAR and sensor zones need no logic: switch them on their zone pages.').pack(anchor='w')

    def build_run(self):
        p=self.views['run']; self.run_text=tk.StringVar(value='Stopped. No robot motion on connection.')
        ttk.Label(p,textvariable=self.run_text,foreground='#005c78',wraplength=700,font=('Segoe UI',12,'bold')).pack(anchor='w',pady=8)
        ttk.Label(p,text='Use Start, Finish pass and Stop above the tabs. You can switch tabs during a run.').pack(anchor='w')
        self.snapshot_text=tk.StringVar(value='Snapshot: none'); ttk.Label(p,textvariable=self.snapshot_text).pack(anchor='w')
        self.count_text=tk.StringVar(value='Passes: 0 | completed IF branches: 0'); ttk.Label(p,textvariable=self.count_text).pack(anchor='w')
        self.run_signals=tk.StringVar(); ttk.Label(p,textvariable=self.run_signals,justify='left').pack(anchor='w',pady=6)
        ttk.Label(p,text='Start runs one pass. A While loop can repeat it. Camera conditions use a fresh snapshot in each pass.',wraplength=700).pack(anchor='w',pady=8)

    def build_setup(self):
        page=self.views['setup']
        def card(title):
            frame=ttk.LabelFrame(page,text=title,padding=10); frame.pack(fill='x',pady=5)
            row=ttk.Frame(frame); row.pack(anchor='w')
            return frame,row
        def buttons(row,*actions):
            for text,fn in actions:
                button=self.button(row,text,fn); button.pack(side='left',padx=3)
            return button
        frame,row=card('1. Robot (MG400)')
        ttk.Label(row,text='IP address').pack(side='left'); ttk.Entry(row,textvariable=self.ip,width=15).pack(side='left',padx=4)
        self.disable_button=buttons(row,('Connect',self.connect),('Disconnect',self.disconnect),('Enable servos',self.enable),('Disable servos',self.disable))
        ttk.Label(frame,textvariable=self.robot_mode_text).pack(anchor='w')
        self.robot_frames_label=ttk.Label(frame,textvariable=self.robot_frames_text); self.robot_frames_label.pack(anchor='w')
        ttk.Label(frame,textvariable=self.status).pack(anchor='w')
        frame,row=card('2. Cameras')
        self.camera_rows=row; self.camera_lines=[]
        for number in self.safety['cameras']: self.add_camera_row(number)
        self.button(frame,'+ Add camera',self.add_camera).pack(anchor='w',pady=(4,0))
        self.lidar_port=tk.StringVar(value=self.safety['lidar_port'])
        self.pico_port=tk.StringVar(value=self.safety['pico_port'])
        for title,var,actions in (
                ('3. LiDAR (optional)',self.lidar_port,(('Start LiDAR',self.start_lidar),('Stop LiDAR',self.stop_lidar))),
                ('4. Pico: LED, buzzer and distance sensor (optional)',self.pico_port,(('Connect Pico',self.start_pico),('Disconnect Pico',self.stop_pico)))):
            frame,row=card(title)
            ttk.Label(row,text='USB port').pack(side='left')
            box=ttk.Combobox(row,textvariable=var,width=14)
            box.configure(postcommand=lambda b=box:b.configure(values=serial_ports()))
            box.pack(side='left',padx=4)
            buttons(row,*actions)
        self.sensor_on=tk.BooleanVar(value=self.safety['sensor_on']); self.sensor_text=tk.StringVar()
        self.sensor_widgets=[ttk.Checkbutton(frame,text='Use the straight-line distance sensor (ultrasonic on D18)',variable=self.sensor_on,command=self.sensor_changed)]
        self.sensor_widgets[0].pack(anchor='w',pady=(8,0))
        ttk.Label(frame,textvariable=self.sensor_text,font=('Segoe UI',11,'bold')).pack(anchor='w')
        ttk.Label(frame,text='Set its red and yellow distances on the Sensor zone page.').pack(anchor='w')
        ttk.Label(page,text='Open a USB port list to choose your device. Your choices are remembered.').pack(anchor='w')

    def add_camera_row(self,number):
        line=ttk.Frame(self.camera_rows); line.pack(anchor='w',pady=2)
        var=tk.StringVar(value=str(number))
        ttk.Label(line,text='Camera number').pack(side='left')
        combo=ttk.Combobox(line,textvariable=var,values=list(range(10)),width=4); combo.pack(side='left',padx=4)
        self.button(line,'Start',lambda:self.camera_row(var,self.start_camera)).pack(side='left',padx=3)
        self.button(line,'Stop',lambda:self.camera_row(var,self.stop_camera)).pack(side='left',padx=3)
        state=ttk.Label(line,width=10); state.combo=combo
        entry=(var,state)
        if self.camera_lines: self.button(line,'Remove',lambda:self.remove_camera(entry,line)).pack(side='left',padx=3)
        state.pack(side='left',padx=8); self.camera_lines.append(entry)

    def camera_numbers(self):
        return sorted({int(var.get()) for var,_ in self.camera_lines if var.get().isdigit()})

    def save_camera_list(self):
        self.remember(cameras=[var.get() for var,_ in self.camera_lines])

    def camera_row(self,var,action):
        self.show_camera(var.get()); action(); self.save_camera_list()

    def add_camera(self):
        self.add_camera_row(next(n for n in range(100) if n not in self.camera_numbers())); self.save_camera_list()

    def remove_camera(self,entry,line):
        self.editable(); var=entry[0]
        index=int(var.get()) if var.get().isdigit() else None
        if any(a['camera']==index for a in self.config['areas']): raise ValueError('Delete the signals of this camera first.')
        if index in self.feeds and self.feeds[index].monitoring: raise ValueError('Stop this camera first.')
        self.camera_lines.remove(entry); line.destroy(); self.save_camera_list()

    def show_camera(self,index):
        if not str(index).isdigit() or not 0<=int(index)<=99: raise ValueError('Camera number must be 0–99.')
        index=int(index)
        if index!=self.view: self.view=index; self.frozen=None; self.pending_rect=None
        self.camera_index.set(str(index))
        if self.frame is None: self.live.clear(self.camera_note); self.mask.clear('Start this camera on Setup')

    def areas_of(self,index):
        return [a for a in self.config['areas'] if a['camera']==index]

    def needed_cameras(self):
        names=referenced_signals(self.config)
        return {a['camera'] for a in self.config['areas'] if a['name'] in names}

    def reset_signals(self):
        for feed in self.feeds.values(): feed.policy.reset()

    def signal_snapshot(self,names):
        snapshot={}
        for area in self.config['areas']:
            if area['name'] in names:
                feed=self.feeds.get(area['camera'])
                if not feed or not feed.monitoring: raise ValueError(f"Waiting for camera {area['camera']}.")
                snapshot.update(feed.policy.snapshot({area['name']}))
        return snapshot

    def sensor_changed(self):
        if not (self.auto or self.busy) and self.sensor_on.get()!=self.safety['sensor_on']:
            self.remember(sensor_on=self.sensor_on.get()); self.verified.set(False)

    def rules_box(self,parent,source):
        box=ttk.LabelFrame(parent,text='What the robot does',padding=8); box.pack(anchor='w',fill='x',pady=(0,8))
        ttk.Label(box,text='GREEN zone: run at normal speed.').pack(anchor='w')
        row=ttk.Frame(box); row.pack(anchor='w',pady=2)
        slow=ttk.Checkbutton(row,text='YELLOW zone: beep and slow to',variable=self.rule_vars[source+'_slow'],command=self.rules_changed); slow.pack(side='left')
        spin=ttk.Spinbox(row,from_=10,to=100,increment=5,width=4,textvariable=self.slow_var,command=self.rules_changed); spin.pack(side='left',padx=4)
        ttk.Label(row,text='% speed').pack(side='left')
        for event in ('<FocusOut>','<Return>'): spin.bind(event,lambda e:self.rules_changed())
        stop=ttk.Checkbutton(box,text='RED zone: alarm and stop; restart 3 s after it clears',variable=self.rule_vars[source+'_stop'],command=self.rules_changed); stop.pack(anchor='w')
        self.rule_widgets+=[slow,spin,stop]

    def rules_changed(self):
        if self.auto or self.busy: return
        values={key:var.get() for key,var in self.rule_vars.items()}
        try: values['slow_percent']=min(100,max(10,int(self.slow_var.get())))
        except ValueError: values['slow_percent']=self.safety['slow_percent']
        if any(self.safety[k]!=v for k,v in values.items()): self.remember(**values); self.verified.set(False)
        self.slow_var.set(str(self.safety['slow_percent']))

    def build_sensor_page(self):
        page=self.views['sensor']
        self.rules_box(page,'sensor')
        on=ttk.Checkbutton(page,text='Use the straight-line distance sensor (connect the Pico on Setup)',variable=self.sensor_on,command=self.sensor_changed)
        on.pack(anchor='w'); self.sensor_widgets.append(on)
        ttk.Label(page,textvariable=self.sensor_text,font=('Segoe UI',11,'bold')).pack(anchor='w',pady=4)
        self.beam=SensorZone(page,self.sensor_dragged); self.beam.pack(fill='x',pady=4)
        row=ttk.Frame(page); row.pack(anchor='w')
        def slider(text,key,colour):
            scale=Slider(row,2,400,1,length=300,colour=colour,fmt='{:.0f} cm',label=text)
            scale.set(self.safety[key]); scale.pack(side='left',padx=(0,16)); self.sensor_widgets.append(scale)
            return scale
        self.red_scale=slider('RED zone: closer than','sensor_danger_cm',RED)
        self.yellow_scale=slider('YELLOW zone: closer than','sensor_warning_cm',AMBER)
        for scale in (self.red_scale,self.yellow_scale): scale.configure(command=lambda _v:self.sensor_zones_changed())
        ttk.Label(page,text='Drag the red or yellow line, or use the sliders. The sensor sees only a narrow straight line.').pack(anchor='w',pady=4)

    def sensor_zones_changed(self):
        if self.auto or self.busy: return
        danger=min(int(self.red_scale.get()),398); warning=max(int(self.yellow_scale.get()),danger+2)
        if (danger,warning)!=(self.safety['sensor_danger_cm'],self.safety['sensor_warning_cm']):
            self.remember(sensor_danger_cm=danger,sensor_warning_cm=warning); self.verified.set(False)
        self.red_scale.set(danger); self.yellow_scale.set(warning)

    def sensor_dragged(self,danger,warning):
        self.red_scale.set(danger); self.yellow_scale.set(warning); self.sensor_zones_changed()
    def sensor_reading(self):
        if not (self.safety['sensor_on'] and self.pico): return None
        try: return self.pico.read_sensor()
        except RuntimeError: return None
    def sensor_summary(self):
        if not self.safety['sensor_on']: return 'off'
        state=self.sensor_reading()
        if state is None: return 'no reading'
        distance=self.pico.distance
        return ('nothing in range' if distance is None else f'{distance:.0f} cm')+' · '+{'Safe':'green','Warning':'yellow','Danger':'RED'}[state]
    def remember(self,**values):
        self.safety.update(values); save_settings(self.safety)

    def build_lidar(self):
        page=self.views['lidar']
        left=ttk.Frame(page); left.pack(side='left',anchor='n',padx=(0,10))
        self.rule_vars={key:tk.BooleanVar(value=self.safety[key]) for key in RULES}
        self.slow_var=tk.StringVar(value=str(self.safety['slow_percent'])); self.rule_widgets=[]
        self.rules_box(left,'lidar')
        def slider(text,limits,key,colour):
            scale=Slider(left,limits[0],limits[1],0.05,length=290,colour=colour,fmt='{:.2f} m',label=text)
            scale.set(self.safety[key]); scale.pack(anchor='w',pady=(0,2))
            return scale
        self.danger_scale=slider('RED zone distance',DANGER_RANGE,'danger',RED)
        self.warning_scale=slider('YELLOW zone distance',WARNING_RANGE,'warning',AMBER)
        self.safe_text=tk.StringVar()
        ttk.Label(left,textvariable=self.safe_text,foreground=GREEN,font=('Segoe UI',11,'bold')).pack(anchor='w')
        for text,fn in (('Back to circles (use sliders)',self.use_circles),('Load shape from zones.py',self.load_shape)):
            self.button(left,text,fn).pack(anchor='w',pady=3)
        self.zone_note=tk.StringVar()
        ttk.Label(left,textvariable=self.zone_note,foreground=RED,wraplength=300).pack(anchor='w')
        ttk.Label(left,wraplength=300,text='Drag a square to reshape. Double-click a line adds a point; right-click removes one.').pack(anchor='w',pady=6)
        right=ttk.Frame(page); right.pack(side='left',fill='both',expand=True)
        self.lidar_status=ttk.Label(right,text='Off. Start the LiDAR on the Setup page.',padding=6); self.lidar_status.pack(fill='x')
        self.editor=ZoneEditor(right,self.shape_changed,self.zone_note.set); self.editor.pack(fill='both',expand=True)
        for scale in (self.danger_scale,self.warning_scale):
            scale.configure(command=lambda _value:self.apply_zones())
        self.show_zones()

    def show_zones(self):
        custom=self.safety['shape']
        self.editor.boundary=[list(ring) for ring in boundaries(self.safety)]
        self.editor.shape=custom or [octagon(self.safety['danger']),octagon(self.safety['warning'])]
        self.safe_text.set('Safe: outside your yellow shape' if custom else f"Safe: farther than {self.safety['warning']:.2f} m")
        self.editor.redraw()

    def commit_zones(self,candidate):
        zones=boundaries(candidate)
        self.safety=candidate; save_settings(candidate)
        if self.lidar: self.lidar.boundaries=zones
        self.verified.set(False); self.show_zones()

    def apply_zones(self):
        danger,warning=clamp(self.danger_scale.get(),self.warning_scale.get())
        if self.auto or self.busy or self.safety['shape']: return
        if (danger,warning)!=(self.safety['danger'],self.safety['warning']):
            self.commit_zones(dict(self.safety,danger=danger,warning=warning))
        self.danger_scale.set(danger); self.warning_scale.set(warning)

    def shape_changed(self,shape):
        try:
            self.editable(); self.commit_zones(dict(self.safety,shape=shape))
        except Exception as error:
            self.show_zones(); self.warn(str(error))

    def use_circles(self):
        self.editable(); self.zone_note.set(''); self.commit_zones(dict(self.safety,shape=None))

    def load_shape(self):
        self.editable(); self.commit_zones(dict(self.safety,shape=shape_from_file()))

    def start_pico(self):
        port=self.pico_port.get().strip()
        if not port: raise ValueError('Choose the Pico USB port first.')
        if self.pico and self.pico.is_alive(): raise ValueError('Disconnect the Pico first.')
        if port==self.lidar_port.get().strip(): raise ValueError('The Pico and LiDAR need different ports.')
        self.remember(pico_port=port)
        self.pico=PicoIndicator(port); self.pico.start()

    def stop_pico(self):
        if self.pico: self.pico.done.set()

    def build_help(self):
        text = tk.Text(self.views['help'], wrap='word', width=95, height=10, relief='flat',
                       padx=16, pady=12, bg='white', fg=INK, font=('Segoe UI', 11))
        bar = ttk.Scrollbar(self.views['help'], command=text.yview)
        text.configure(yscrollcommand=bar.set)
        bar.pack(side='right', fill='y'); text.pack(side='left', fill='both', expand=True)
        text.tag_configure('head', font=('Segoe UI', 14, 'bold'), spacing1=12, spacing3=4, foreground=BLUE)
        try:
            lines = (HERE/'README.md').read_text(encoding='utf-8').splitlines()
        except OSError:
            lines = ['README.md was not found next to main.py.']
        for line in lines:
            if line.startswith('#'): text.insert('end', line.lstrip('# ') + '\n', 'head')
            elif not line.startswith(('```', '| ---', '![')): text.insert('end', line.replace('**', '').replace('`', '') + '\n')
        text.configure(state='disabled')

    def next_step(self, status):
        if self.auto or self.busy: return 'Program active. Press Stop program at any time.'
        if self.robot is None: return 'Next: open Setup, check the robot IP and click Connect.'
        if status and status['mode'] == 4: return 'Next: click Enable servos.'
        if not self.config['robot']['points']: return 'Next: record positions on Teach points.'
        if not self.config['program']: return 'Next: build your task on Logic.'
        for index in sorted(self.needed_cameras()):
            if index not in self.feeds or not self.feeds[index].monitoring: return f'Next: start camera {index} on Setup.'
        if uses_lidar(self.config) and not self.lidar_monitoring(): return 'Next: start the LiDAR on the Setup page.'
        if (self.safety['sensor_on'] or uses_sensor(self.config)) and self.sensor_reading() is None: return 'Next: connect the Pico on Setup (distance sensor).'
        if not self.verified.get(): return 'Next: check the station, then switch on "I checked".'
        return 'Ready. Click Start program.'

    def update_banner(self, status):
        held = bool(self.robot and self.robot.held.is_set())
        zone = self.lidar_scan.state if self.lidar_monitoring() else None
        sensor = self.sensor_reading()
        supervisor = self.supervisor
        remaining = supervisor.remaining if supervisor else None
        running = self.auto or self.busy
        where = ' and '.join(name for name, red in (('LiDAR', zone == DANGER and self.safety['lidar_stop']),
                             ('sensor', sensor == DANGER and self.safety['sensor_stop'])) if red)
        if held and where: text, colour = f'STOPPED: {where} red zone. Buzzer on.', RED
        elif held and remaining is not None: text, colour = f'Area clear. Robot restarts in {max(1, int(remaining + .99))} s', AMBER
        elif held: text, colour = 'Robot paused', RED
        elif where: text, colour = f'Object in the {where} red zone', RED
        elif self.stopping: text, colour = 'Stopping the robot', RED
        elif running and supervisor and supervisor.level == 1:
            text, colour = f"Yellow zone: running slowly at {self.safety['slow_percent']}% speed", AMBER
        elif running: text, colour = 'Program running', GREEN
        else: text, colour = self.run_text.get(), SLATE
        live = [str(i) for i, feed in sorted(self.feeds.items()) if feed.monitoring and feed.frame is not None]
        pico = self.pico.state if self.pico else 'off'
        states = {'LiDAR': zone, 'Sensor': sensor}
        alert = {name: RED if state == DANGER else AMBER for name, state in states.items() if state in (DANGER, WARNING)}
        if held: alert['Robot'] = AMBER
        for name, on, detail in (
                ('Robot', status is not None, MODES.get(status['mode'], status['mode']) if status else 'not connected'),
                ('Camera', bool(live), ', '.join(live) + ' live' if live else 'off'),
                ('LiDAR', zone not in (None, UNKNOWN), zone or 'off'),
                ('Pico', pico == 'connected', pico[:40]),
                ('Sensor', sensor is not None, self.sensor_summary())):
            put(self.chips[name], text=f'●  {name}: {detail}', style=pill_style('Chip', alert.get(name, GREEN if on else SLATE)))
        put(self.banner, text=text, style=pill_style('Banner', colour), wraplength=max(400, self.root.winfo_width() - 70))
        say(self.hint, self.next_step(status))
    def lidar_monitoring(self):
        return self.lidar is not None and not self.lidar.stop_event.is_set()

    def start_lidar(self):
        self.editable()
        if self.lidar and self.lidar.is_alive():
            raise ValueError('Stop LiDAR and wait for it to release the port before restarting.')
        port = self.lidar_port.get().strip()
        if not port:
            raise ValueError('Choose the LiDAR USB port on Setup.')
        if self.pico and self.pico.is_alive() and port == self.pico.port:
            raise ValueError('The Pico and LiDAR need different ports.')
        zones = boundaries(self.safety)
        self.remember(lidar_port=port)
        self.lidar = LidarMonitor(port, zones)
        self.verified.set(False)
        self.lidar.start()
        self.log('LiDAR started', port=port, boundaries=zones)
        self.update_lidar()
        self.draw_lidar()

    def stop_lidar(self):
        if not self.lidar_monitoring():
            return
        self.lidar.stop_event.set()
        if self.lidar_guard is not None:
            self.halt('LiDAR stopped during the program.', force_disconnect=True)
        self.verified.set(False)
        self.update_lidar()

    def update_lidar(self):
        if self.lidar is None:
            return
        scan, _ = self.lidar.read()
        if self.lidar.stop_event.is_set():
            scan = Scan(UNKNOWN, 'LiDAR stopped')
        if scan == self.lidar_scan:
            return
        if scan.state != self.lidar_scan.state:
            self.log('LiDAR zone changed', zone=scan.state, detail=scan.detail, returns=len(scan.points))
        self.lidar_scan = scan
        detail = scan.detail or f'{len(scan.points)} valid returns'
        status = scan.state if self.lidar_monitoring() else 'Off'
        self.lidar_status.configure(text=f'{status} · {detail}', background=ZONE_COLOURS[scan.state])
        if self.editor.winfo_ismapped():
            self.draw_lidar()

    def draw_lidar(self):
        self.editor.points=self.lidar_scan.points if self.lidar_monitoring() else ()
        self.editor.state=self.lidar_scan.state
        self.editor.redraw()

    def point_names(self): return {p['name']:p['id'] for p in self.config['robot']['points']}
    def refresh(self):
        self.point_tree.delete(*self.point_tree.get_children())
        for p in self.config['robot']['points']: self.point_tree.insert('', 'end',iid=p['id'],text=p['name'],values=(', '.join(f'{x:.2f}' for x in p['pose']),p['source']))
        for k,v in self.settings.items(): v.set(str(self.config['robot']['settings'][k]))
        self.area_tree.delete(*self.area_tree.get_children()); self.shown_rows={}; self.drawn=None
        for a in self.config['areas']: self.area_tree.insert('','end',iid=a['name'],text=a['name'],values=(a['camera'],str(a['rect']),'—',a['min_pixels'],'Unknown'))
        for index in sorted({a['camera'] for a in self.config['areas']}-set(self.camera_numbers())): self.add_camera_row(index)
        self.refresh_program(); self.action_fields(); self.display_signals()
    def refresh_program(self,select=None):
        self.program_tree.delete(*self.program_tree.get_children()); depth=0
        points={p['id']:p['name'] for p in self.config['robot']['points']}
        for i,s in enumerate(self.config['program']):
            kind=s['type']
            if kind in END_FOR.values(): depth=max(0,depth-1)
            detail = self.step_detail(s, points)
            self.program_tree.insert('','end',iid=str(i),values=(f'{i+1}. '+('    '*depth)+kind,detail))
            if kind in END_FOR: depth+=1
        if select is not None and 0<=select<len(self.config['program']): self.program_tree.selection_set(str(select)); self.program_tree.see(str(select))

    def step_detail(self, step, points):
        kind = step['type']
        if kind in ('If', 'While'):
            source = step.get('source', 'camera')
            if source == 'run':
                return RUN_TARGET
            target = {'zone': ZONE_TARGET, 'sensor': SENSOR_TARGET}.get(source) or step['signal']
            return f"{target} = {step['equals']}"
        if kind in ('MoveJ', 'MoveL'):
            return points.get(step['point'], '')
        if kind == 'DO':
            channel = step['channel']
            levels = ('Low', 'High') if channel in CONVEYOR_OUTPUTS else ('OFF', 'ON')
            return f"{OUTPUT_LABELS[channel]} = {levels[step['on']]}"
        if kind == 'Set speed':
            return f"{step['percent']}% of base speed"
        if kind == 'Wait':
            return f"{step['seconds']} s"
        return str(step.get('count', ''))

    def action_fields(self):
        if not hasattr(self,'target_combo'): return
        kind = self.kind.get()
        values = []
        if kind in ('If', 'While'):
            values = [CAMERA_PREFIX + area['name'] for area in self.config['areas']]
            if kind == 'While':
                values.insert(0, RUN_TARGET)
        elif kind in ('MoveJ', 'MoveL'):
            values = list(self.point_names())
        elif kind == 'DO':
            values = list(OUTPUT_LABELS.values())
        self.target_combo.configure(values=values)
        if self.target.get() not in values: self.target.set(values[0] if values else '')
        self.value_fields()

    def value_fields(self):
        kind, target = self.kind.get(), self.target.get()
        choices = ()
        entry = 'disabled'
        label = 'Value'
        if kind in ('If', 'While') and target != RUN_TARGET:
            choices = ZONES if target == ZONE_TARGET else ('Object', 'Clear') if target == SENSOR_TARGET else ('0', '1')
        elif kind == 'DO':
            choices = ('Low', 'High') if target in CONVEYOR_OUTPUTS.values() else ('0', '1')
        elif kind in ('Wait', 'Repeat', 'Set speed'):
            entry = 'normal'
            label = {'Wait': 'Seconds', 'Repeat': 'Count', 'Set speed': 'Base speed %'}[kind]
        self.value_label.set(label)
        self.value_combo.configure(values=choices, state='readonly' if choices else entry)
        if choices and self.value.get() not in choices:
            self.value.set(choices[0] if target in (ZONE_TARGET, SENSOR_TARGET) else choices[-1])

    def selected(self,tree):
        selection=tree.selection()
        if not selection: raise ValueError('Select a row first.')
        return selection[0]
    def select_area(self):
        if not self.area_tree.selection(): return
        a=next(a for a in self.config['areas'] if a['name']==self.area_tree.selection()[0])
        if a['camera']!=self.view: self.show_camera(a['camera'])
        self.area_name.set(a['name']); self.minimum.set(str(a['min_pixels'])); self.pending_rect=None
        for k,v in self.rgb.items(): v.set(str(a['rgb'][k]))
    def candidate_area(self,rect):
        return dict(name=self.area_name.get().strip(),camera=self.view,rect=rect,rgb={k:int(v.get()) for k,v in self.rgb.items()},min_pixels=int(self.minimum.get()))
    def add_area(self):
        self.editable()
        if warning := self.camera_profile_warning():
            raise ValueError(warning)
        if self.pending_rect is None: raise ValueError('Freeze an image and drag a rectangle first.')
        c=deepcopy(self.config); c['areas'].append(self.candidate_area(self.pending_rect))
        program=c['program']; c['program']=[]; validate_config(c); c['program']=program
        self.config=c; self.invalidate(); self.refresh(); self.pending_rect=None
        names = {area['name'] for area in c['areas']}
        next_name = next(f'Area{i}' for i in range(1, len(names)+2) if f'Area{i}' not in names)
        self.area_name.set(next_name)
        self.notice.set(f"Camera signal added: {c['areas'][-1]['name']}. Draw another area or use it in Logic.")
    def update_area(self):
        self.editable()
        if warning := self.camera_profile_warning():
            raise ValueError(warning)
        name=self.selected(self.area_tree); c=deepcopy(self.config)
        old=next(a for a in c['areas'] if a['name']==name); new=self.candidate_area(self.pending_rect or old['rect'])
        if not self.pending_rect: new['camera']=old['camera']
        c['areas'][c['areas'].index(old)]=new
        for s in c['program']:
            if s.get('signal')==name: s['signal']=new['name']
        # Permit unfinished editor blocks while still validating the area.
        program=c['program']; c['program']=[]; validate_config(c); c['program']=program
        self.config=c; self.invalidate(); self.refresh(); self.pending_rect=None
    def delete_area(self):
        self.editable(); name=self.selected(self.area_tree)
        if any(s.get('signal')==name for s in self.config['program']): raise ValueError('Remove If or While references to this area before deleting it.')
        self.config['areas']=[a for a in self.config['areas'] if a['name']!=name]; self.invalidate(); self.refresh()
    def freeze(self):
        self.editable()
        if warning := self.camera_profile_warning():
            raise ValueError(warning)
        if self.frame is None: raise ValueError('No camera image received yet.')
        self.frozen=self.frame.copy(); self.pending_rect=None; self.invalidate(); self.notice.set('Drag a rectangle on the frozen image, then Add or Update. Return to live before starting.')
    def unfreeze(self):
        self.editable(); self.frozen=None; self.pending_rect=None; self.invalidate()
    def clear_sample(self):
        self.sample_xy=None
        self.live.canvas.delete('pixel-sample')
        self.sample_text.set('Hover over the image to read pixel (x, y) and RGB values.')
    def sample_source(self):
        if self.frozen is not None:
            return self.frozen
        return self.frame
    def sample_event(self,event):
        source=self.sample_source()
        if source is None or self.live.geometry is None:
            self.clear_sample(); return
        self.sample_xy=map_pixel(event.x,event.y,self.live.geometry,source.shape[1],source.shape[0])
        self.draw_sample()
    def draw_sample(self):
        canvas=self.live.canvas
        canvas.delete('pixel-sample')
        source=self.sample_source()
        if self.sample_xy is None or source is None or self.live.geometry is None:
            self.clear_sample(); return
        x,y=self.sample_xy
        h,w=source.shape[:2]
        if not (0<=x<w and 0<=y<h):
            self.clear_sample(); return
        # Read original BGR pixels, never the coloured outlines drawn for display.
        blue,green,red=(int(v) for v in source[y,x])
        state='FROZEN' if self.frozen is not None else 'LAST RECEIVED' if not self.monitoring else 'LIVE'
        label=f"{state} pixel ({x}, {y})\nRGB ({red}, {green}, {blue})"
        self.sample_text.set(label.replace('\n',' | '))
        left,top,width,height=self.live.geometry
        cx,cy=left+(x+.5)*width/w,top+(y+.5)*height/h
        for colour,thickness in (('black',4),('white',2)):
            canvas.create_line(cx-6,cy,cx+6,cy,fill=colour,width=thickness,tags='pixel-sample')
            canvas.create_line(cx,cy-6,cx,cy+6,fill=colour,width=thickness,tags='pixel-sample')
        text=canvas.create_text(left+8,top+8,text=label,anchor='nw',fill='white',font=('Segoe UI',10,'bold'),tags='pixel-sample')
        x0,y0,x1,y1=canvas.bbox(text)
        background=canvas.create_rectangle(x0-4,y0-3,x1+4,y1+3,fill='#152536',outline='white',tags='pixel-sample')
        canvas.tag_lower(background,text)
        canvas.create_rectangle(x1+10,y0,x1+28,y0+18,fill=f'#{red:02x}{green:02x}{blue:02x}',outline='white',tags='pixel-sample')
    def pixel(self,e):
        if self.frozen is None or self.live.geometry is None: return None
        return map_pixel(e.x,e.y,self.live.geometry,self.frozen.shape[1],self.frozen.shape[0])
    def draw_begin(self,e):
        if self.auto or self.busy or self.job: return
        if self.frozen is None and self.frame is not None: self.safe(self.freeze)
        self.draw_start=self.pixel(e)
    def draw_move(self,e):
        if self.draw_start and self.pixel(e):
            x,y=self.pixel(e); a,b=self.draw_start
            self.pending_rect=[min(a,x),min(b,y),max(a,x)+1,max(b,y)+1]
    def draw_end(self,e):
        drawn=self.draw_start is not None
        self.draw_move(e); self.draw_start=None
        rect=self.pending_rect
        if drawn and rect and self.frozen is not None and min(rect[2]-rect[0],rect[3]-rect[1])>=4:  # not a plain click
            self.auto_colour(rect)
    def auto_colour(self,rect):
        x0,y0,x1,y1=rect
        pixels=cv2.cvtColor(self.frozen[y0:y1,x0:x1],cv2.COLOR_BGR2RGB).reshape(-1,3)
        low=np.clip(np.percentile(pixels,10,axis=0)-25,0,255).astype(int)
        high=np.clip(np.percentile(pixels,90,axis=0)+25,0,255).astype(int)
        for i,c in enumerate('rgb'):
            self.rgb[c+'_min'].set(str(low[i])); self.rgb[c+'_max'].set(str(high[i]))
        matching=int(np.all((pixels>=low)&(pixels<=high),axis=1).sum())
        self.minimum.set(str(max(1,matching//2)))
    def record(self):
        self.editable()
        if not self.robot: raise ValueError('Connect a robot first.')
        name=self.point_name.get().strip()
        if name in self.point_names(): raise ValueError('Use a unique point name.')
        self.config['robot']['points'].append(record_point(name,self.robot.status())); self.invalidate(); self.refresh()
        self.point_name.set(next(f'Point{i}' for i in range(1, 1000) if f'Point{i}' not in self.point_names()))
    def rename_point(self):
        self.editable(); key=self.selected(self.point_tree); name=self.point_name.get().strip()
        if not name or len(name)>60 or name in self.point_names(): raise ValueError('Type a new, unique point name first.')
        next(p for p in self.config['robot']['points'] if p['id']==key)['name']=name
        self.invalidate(); self.refresh()
    def delete_point(self):
        self.editable(); point=self.selected(self.point_tree)
        if any(s.get('point')==point for s in self.config['program']): raise ValueError('Remove program references before deleting this point.')
        self.config['robot']['points']=[p for p in self.config['robot']['points'] if p['id']!=point]
        for row in self.config['robot']['assignments']:
            for k,v in row.items():
                if v==point: row[k]=''
        self.invalidate(); self.refresh()
    def import_points(self):
        self.editable(); path=filedialog.askopenfilename(parent=self.root,filetypes=[('MG400 points project','*.json')])
        if not path: return
        project=load_project(path)
        if any(point['source']!='real' for point in project['points']):
            raise ValueError('Import points recorded from the real MG400, not synthetic points.')
        if self.config['robot']['points'] and not messagebox.askyesno('Replace points?','Replace taught points and clear the conditional program?',parent=self.root): return
        project['program']=[]; self.config['robot']=project; self.config['program']=[]; self.invalidate(); self.refresh()
    def new_project(self):
        self.editable()
        if any(f.monitoring or f.camera for f in self.feeds.values()): raise ValueError('Stop all cameras and wait for them to close before creating a new project.')
        if not messagebox.askyesno('New project','Clear areas, taught points and the program? Save your current project first.',parent=self.root): return
        self.config=new_config(); self.feeds={}; self.frozen=None
        self.clear_sample()
        self.results={}; self.pending_rect=None; self.passes=self.branches=0
        self.count_text.set('Passes: 0 | completed IF branches: 0'); self.snapshot_text.set('Snapshot: none')
        self.invalidate(); self.refresh(); self.notice.set('Empty project created. Connect the MG400 and build a program in Logic.')
    def apply_settings(self):
        self.editable(); c=deepcopy(self.config)
        for k,v in self.settings.items(): c['robot']['settings'][k]=int(v.get())
        program=c['program']; c['program']=[]; validate_config(c); c['program']=program
        self.config=c; self.invalidate()
    def make_step(self):
        kind=self.kind.get(); step={'type':kind}
        target, value = self.target.get(), self.value.get()
        if kind in ('If', 'While'):
            if target == RUN_TARGET:
                step['source'] = 'run'
            elif target == ZONE_TARGET:
                step.update(source='zone', equals=value)
            elif target == SENSOR_TARGET:
                step.update(source='sensor', equals=value)
            else:
                if not target: raise ValueError('Add a camera signal first (Camera and signals page), or use While Run requested.')
                step.update(signal=target.removeprefix(CAMERA_PREFIX), equals=int(value))
        elif kind in ('MoveJ','MoveL'):
            if target not in self.point_names(): raise ValueError('Choose a taught point.')
            step['point']=self.point_names()[target]
        elif kind=='DO':
            channel = next(number for number, name in OUTPUT_LABELS.items() if name == target)
            level = ('Low', 'High').index(value) if channel in CONVEYOR_OUTPUTS else int(value)
            step.update(channel=channel, on=level)
        elif kind=='Wait': step['seconds']=float(value)
        elif kind=='Repeat': step['count']=int(value)
        elif kind=='Set speed': step['percent']=int(value)
        return step
    def add_step(self):
        self.editable(); program=self.config['program']; step=self.make_step(); kind=step['type']
        looped=bool(program) and program[0]['type']=='While'
        selection=self.program_tree.selection()
        row=int(selection[0])+1 if selection else len(program)
        if looped: row=max(1,min(row,len(program)-1))
        openers={end:start for start,end in END_FOR.items()}
        if kind in openers:
            opener=openers[kind]
            count=sum(s['type']==opener for s in program)
            if count<=sum(s['type']==kind for s in program):
                raise ValueError(f'{kind} is already there: it is added together with {opener}.' if count else f'Add {opener} first; {kind} comes with it.')
            if kind=='EndWhile': row=len(program)
            program.insert(row,step)
        elif kind=='While':
            if looped: raise ValueError('The program already has a While block. Its EndWhile is the last row.')
            program.insert(0,step); program.append({'type':'EndWhile'}); row=0
        else:
            program[row:row]=[step]+([{'type':END_FOR[kind]}] if kind in END_FOR else [])
        self.invalidate(); self.refresh_program(row)
    def pick_place_dialog(self):
        self.editable()
        signals = [area['name'] for area in self.config['areas']]
        point_ids = self.point_names()
        if not signals:
            raise ValueError('Add a monitoring area on Camera and signals first.')
        if not point_ids:
            raise ValueError('Record pickup, placement, and approach points first.')

        dialog = tk.Toplevel(self.root)
        dialog.title('Add pick and place')
        dialog.transient(self.root)
        dialog.resizable(False, False)
        fields = ttk.Frame(dialog, padding=12)
        fields.pack(fill='both')
        signal = tk.StringVar(master=dialog, value=signals[0])
        ttk.Label(fields, text='Camera signal = 1').grid(row=0, column=0, sticky='w', padx=(0, 8))
        signal_select = self.combo(fields, signal, signals, width=30)
        signal_select.grid(row=0, column=1, sticky='ew', pady=3)

        points = {}
        labels = ('Pick approach', 'Pick position', 'Place approach', 'Place position')
        for index, (role, label) in enumerate(zip(ROLES, labels), 1):
            point = tk.StringVar(master=dialog)
            points[role] = point
            ttk.Label(fields, text=label).grid(row=index, column=0, sticky='w', padx=(0, 8))
            self.combo(fields, point, tuple(point_ids), width=30).grid(row=index, column=1, sticky='ew', pady=3)

        error = tk.StringVar(master=dialog)
        ttk.Label(fields, textvariable=error, foreground='#9a4200', wraplength=330).grid(
            row=5, column=0, columnspan=2, sticky='w')

        def add_route():
            try:
                self.editable()
                selected = {role: point_ids[field.get()] for role, field in points.items()
                            if field.get() in point_ids}
                first_row = add_pick_place_route(self.config, signal.get(), selected)
            except ValueError as exc:
                error.set(str(exc))
                return
            self.invalidate()
            self.refresh_program(first_row)
            self.notice.set(f"Added route for {signal.get()}: {points['pick'].get()} → {points['place'].get()}.")
            dialog.destroy()

        buttons = ttk.Frame(fields)
        buttons.grid(row=6, column=0, columnspan=2, sticky='e', pady=(6, 0))
        ttk.Button(buttons, text='Cancel', command=dialog.destroy).pack(side='left', padx=3)
        ttk.Button(buttons, text='Add to Logic', command=add_route).pack(side='left')
        dialog.bind('<Escape>', lambda _event: dialog.destroy())
        dialog.grab_set()
        signal_select.focus_set()

    def update_step(self):
        self.editable(); i=int(self.selected(self.program_tree)); step=self.make_step()
        old=self.config['program'][i]['type']
        if old!=step['type'] and {old,step['type']}&(set(END_FOR)|set(END_FOR.values())):
            raise ValueError('To change a block, delete it and add the new one.')
        self.config['program'][i]=step; self.invalidate(); self.refresh_program(i)
    def partner(self,i):
        program=self.config['program']; kind=program[i]['type']
        openers={end:start for start,end in END_FOR.items()}
        if kind not in END_FOR and kind not in openers: return None
        other,direction=(END_FOR[kind],1) if kind in END_FOR else (openers[kind],-1)
        depth,j=0,i
        while 0<=j<len(program):
            depth+=(program[j]['type']==kind)-(program[j]['type']==other)
            if not depth: return j
            j+=direction
    def duplicate_step(self):
        self.editable(); program=self.config['program']; i=int(self.selected(self.program_tree)); kind=program[i]['type']
        if kind=='While' or kind in END_FOR.values(): raise ValueError('Select an action, If or Repeat row to duplicate.')
        end=self.partner(i) if kind in END_FOR else i
        if end is None: end=i
        program[end+1:end+1]=deepcopy(program[i:end+1]); self.invalidate(); self.refresh_program(end+1)
    def delete_step(self):
        self.editable(); program=self.config['program']; i=int(self.selected(self.program_tree))
        for j in sorted({i,self.partner(i)}-{None},reverse=True): del program[j]
        self.invalidate(); self.refresh_program(min(i,len(program)-1))
    def reorder(self,delta):
        self.editable(); program=self.config['program']; i=int(self.selected(self.program_tree))
        if program[i]['type'] in ('While','EndWhile'): raise ValueError('While stays first and EndWhile stays last.')
        if program[i]['type'] in END_FOR.values(): i=self.partner(i) if self.partner(i) is not None else i
        end=self.partner(i) if program[i]['type'] in END_FOR else i
        j=i if end is None else end
        if delta<0:
            if i==0 or program[i-1]['type'] in END_FOR: raise ValueError('Already at the top of this block.')
            k=self.partner(i-1) if program[i-1]['type'] in END_FOR.values() else i-1
            k=i-1 if k is None else k
            program[k:j+1]=program[i:j+1]+program[k:i]; row=k
        else:
            if j==len(program)-1 or program[j+1]['type'] in END_FOR.values(): raise ValueError('Already at the bottom of this block.')
            m=self.partner(j+1) if program[j+1]['type'] in END_FOR else j+1
            m=j+1 if m is None else m
            program[i:m+1]=program[j+1:m+1]+program[i:j+1]; row=i+(m-j)
        self.invalidate(); self.refresh_program(row)
    def select_step(self):
        if not self.program_tree.selection(): return
        s=self.config['program'][int(self.program_tree.selection()[0])]
        if s['type'] in END_FOR.values(): return
        self.kind.set(s['type']); self.action_fields()
        if s['type'] in ('If', 'While'):
            source = s.get('source', 'camera')
            if source == 'run':
                self.target.set(RUN_TARGET)
            else:
                self.target.set({'zone': ZONE_TARGET, 'sensor': SENSOR_TARGET}.get(source) or CAMERA_PREFIX + s['signal'])
                self.value.set(str(s['equals']))
        elif s['type'] in ('MoveJ','MoveL'): self.target.set(next((p['name'] for p in self.config['robot']['points'] if p['id']==s['point']),''))
        elif s['type']=='DO':
            self.target.set(OUTPUT_LABELS[s['channel']])
            self.value.set(('Low', 'High')[s['on']] if s['channel'] in CONVEYOR_OUTPUTS else str(s['on']))
        elif s['type'] in ('Wait','Repeat'): self.value.set(str(s.get('seconds',s.get('count'))))
        elif s['type']=='Set speed': self.value.set(str(s['percent']))

    def check_program(self):
        validate_config(deepcopy(self.config),True)
        self.update_lidar()
        self.display_signals()
        zone = self.lidar_scan.state
        snapshot = dict(self.current_camera_signals(), **{SENSOR_KEY: None if self.sensor_reading() is None else 'Object' if LEVEL[self.sensor_reading()] else 'Clear'})
        conditions = [self.logic_signals.get()]
        if self.lidar_monitoring():
            conditions.append(f'Current LiDAR zone: {zone}')
        elif uses_lidar(self.config):
            conditions.append('Start LiDAR before running the zone conditions.')
        for index, step in enumerate(self.config['program'], 1):
            if step['type'] in ('If', 'While') and step.get('source') != 'run':
                _, _, matches = condition_result(step, snapshot, zone)
                result = 'Unknown' if matches is None else str(matches)
                conditions.append(f"Row {index}, {step['type']} {self.step_detail(step, {})}: {result}")
        details = '\n'.join(conditions)
        messagebox.showinfo('Program check', f'Program structure and references are valid.\n\n{details}',
                            parent=self.root)

    def connect(self):
        self.editable()
        if self.robot: raise ValueError('Disconnect the current robot first.')
        self.invalidate(); ip=self.ip.get().strip()
        self.remember(ip=ip); self.background(lambda:RealRobot(ip),'connect')
    def disconnect(self):
        self.editable(); robot=self.robot; self.robot=None; self.invalidate()
        if robot: self.background(robot.close,'job')
    def enable(self):
        self.editable()
        robot = self.robot
        if robot is None:
            raise ValueError('Connect a robot first.')
        mode = robot.status()['mode']
        if mode == 5:
            self.notice.set('Robot is already enabled and idle.')
            return
        if mode == 6:
            raise ValueError('The robot is in Drag mode. Exit Drag using the robot teaching controls first.')
        if mode != 4:
            raise ValueError(f"Enable requires Disabled mode. The robot currently reports {MODES.get(mode, mode)}.")
        speed = self.config['robot']['settings']['speed']
        self.background(lambda: robot.enable(speed), 'job')

    def disable(self):
        self.editable()
        if self.robot is None:
            raise ValueError('Connect a robot first.')
        self.background(self.robot.disable, 'disable')

    def test_output(self, channel, level):
        self.editable()
        robot = self.robot
        if robot is None or robot.host != self.ip.get().strip() or robot.status()['mode'] != 5:
            raise ValueError('Connect to the selected MG400, enable servos and wait for idle.')
        if not self.verified.get():
            raise ValueError('Verify the station and I/O setup before testing an output.')

        def write():
            robot.output(channel, level)
            return channel, level

        self.background(write, 'output_test')

    def start_camera(self):
        self.editable(); index=self.view
        if self.monitoring or self.camera: raise ValueError(f'Camera {index} is already running or still closing.')
        self.remember(camera=str(index)); self.camera=CameraWorker(index); self.camera.start()
        self.feed.analysed=None; self.drawn=None; self.opened_at=time.monotonic(); self.frame=None; self.frozen=None; self.monitoring=True; self.invalidate()
        self.clear_sample()
        self.camera_note=f'Opening camera {index}...'; self.feed.warning=''
        self.live.clear(self.camera_note); self.mask.clear('Waiting for camera frames')
        self.sync_global_controls()
    def stop_camera(self):
        if self.view in self.needed_cameras():
            if self.auto or self.busy:
                self.halt('Camera stopped during a camera-dependent run.')
            self.verified.set(False)
        if self.camera: self.camera.stop_event.set()
        self.monitoring=False; self.frame=None; self.frozen=None; self.results={}; self.feed.analysed=None; self.policy.reset()
        self.live.clear('Camera stopped'); self.mask.clear('Camera stopped')
        self.clear_sample(); self.feed.warning=''
        self.camera_note='Camera stopped'; self.display_signals(); self.sync_global_controls()
    def require_camera_frame(self):
        for index in sorted(self.needed_cameras()):
            feed=self.feeds.get(index)
            if not feed or not feed.monitoring or feed.frame is None:
                raise ValueError(f'Start camera {index} on Setup and wait for a live image.')
    def camera_required(self):
        return bool(referenced_signals(self.config))

    def captured_camera_profile(self):
        return None if self.frame is None else [self.frame.shape[1],self.frame.shape[0]]
    def camera_profile_warning(self,index=None):
        index=self.view if index is None else index
        feed=self.feeds.get(index); saved=self.config['cameras'].get(str(index))
        if not self.areas_of(index) or saved is None or not feed or feed.frame is None: return ''
        live=[feed.frame.shape[1],feed.frame.shape[0]]
        if live==list(saved): return ''
        return (f'Camera {index} now gives {live[0]}×{live[1]}, but its signals were drawn at {saved[0]}×{saved[1]}. '
                'Delete and draw them again.')
    def check_run_conditions(self):
        validate_config(deepcopy(self.config),True)
        if self.camera_required():
            self.require_camera_frame()
            if self.frozen is not None:
                raise ValueError('Return to live camera view before starting.')
            for index in sorted(self.needed_cameras()):
                if warning := self.camera_profile_warning(index):
                    raise ValueError(warning)
        if not self.robot: raise ValueError('Robot disconnected. Click Connect, then verify setup before running.')
        if not self.verified.get(): raise ValueError('Confirm station setup, motion paths, sensors used, and I/O polarity.')
        if self.logging_error: raise ValueError('Evidence logging failed: '+self.logging_error)
        if self.robot.source!='real': raise ValueError('Connect the real MG400.')
        if self.robot.host!=self.ip.get().strip(): raise ValueError('Connected robot differs from selected IP.')
        status=self.robot.status()
        if not 0<=time.monotonic()-status['stamp']<=1: raise ValueError('Robot feedback is stale.')
        require_default_frames(status['frame'])
        if status['mode']!=5: raise ValueError('Cannot run in '+MODES.get(status['mode'],str(status['mode']))+'. Exit Drag and enable the robot; wait for idle.')
        used={s['point'] for s in self.config['program'] if 'point' in s}
        for p in self.config['robot']['points']:
            if p['id'] in used: self.robot.check_point(p)
        return status
    def start(self):
        self.editable(); self.rules_changed()
        uses_camera = self.camera_required()
        if uses_camera and self.frozen is not None:
            self.require_camera_frame()
            if self.pending_rect is not None:
                raise ValueError('Add or update your drawn area, or click Return to live to discard the drawing, before starting.')
            self.frozen=None; self.reset_signals()
            self.notice.set('Preview returned to live camera. Waiting for fresh stable signals.')
        self.check_run_conditions()
        rules = self.safety
        runner = Runner(self.robot, self.config['robot'])
        monitor = self.lidar if self.lidar_monitoring() else None
        lidar_rules = rules['lidar_slow'] or rules['lidar_stop']
        if monitor is None and uses_lidar(self.config):
            raise ValueError('This program uses a LiDAR zone. Start the LiDAR on the Setup page.')
        use_sensor = rules['sensor_on'] and (rules['sensor_slow'] or rules['sensor_stop'])
        if (use_sensor or uses_sensor(self.config)) and self.sensor_reading() is None:
            raise ValueError('Connect the Pico on Setup, or switch off the distance sensor.')
        if monitor is None and lidar_rules and not messagebox.askyesno('LiDAR is off',
                'The LiDAR is not running, so its zones will not slow or stop the robot. Start anyway?', parent=self.root):
            return
        sources, zone, stop_on_red = [], None, rules['lidar_stop']
        if monitor:
            zone = monitor.read()[0].state
            if zone == UNKNOWN and (lidar_rules or uses_lidar(self.config)): raise ValueError('No fresh LiDAR data yet.')
            if zone == DANGER and stop_on_red: raise ValueError('Someone is in the LiDAR red zone. Clear it, then start.')
            if lidar_rules: sources.append((lidar_level(monitor), rules['lidar_slow'], stop_on_red))
        if use_sensor:
            if self.sensor_reading() == DANGER and rules['sensor_stop']:
                raise ValueError('The sensor sees an object in its red zone. Clear it, then start.')
            pico = self.pico
            sources.append((lambda: LEVEL[pico.read_sensor()], rules['sensor_slow'], rules['sensor_stop']))
        guard, robot = None, self.robot
        if monitor or sources:
            def guard():
                # Runner thread only: waits out a pause, fails on lost LiDAR data.
                while True:
                    robot.checkpoint(runner.cancel)
                    if monitor is None: return UNKNOWN
                    state = monitor.read()[0].state
                    if state == UNKNOWN and (lidar_rules or uses_lidar_zone): raise RuntimeError('LiDAR data lost.')
                    if state != DANGER or not stop_on_red: return state
                    time.sleep(.02)
        uses_lidar_zone = uses_lidar(self.config)
        self.log('program started', configuration=self.config, zone=zone, lidar_monitoring=monitor is not None,
                 rules={key: rules[key] for key in (*RULES, 'slow_percent', 'sensor_on', 'sensor_danger_cm', 'sensor_warning_cm')})
        if self.logging_error:
            raise ValueError('Cannot record the run: '+self.logging_error)
        self.lidar_guard = guard
        self.runner = runner
        if sources:
            robot.set_speed(self.config['robot']['settings']['speed'])
            supervisor = Supervisor(robot, sources, rules['slow_percent']/100)
            supervisor.step(); supervisor.start(); self.supervisor = supervisor
        for feed in self.feeds.values(): feed.snapshot_floor = feed.frame_id
        self.reset_signals(); self.auto=True; self.pause=False; self.quiet=False
        self.run_text.set('Waiting for fresh stable camera signals.' if uses_camera else 'Program ready.')
        self.sync_global_controls()
    def end_supervision(self):
        if self.supervisor:
            self.supervisor.done.set(); self.supervisor.join(timeout=3); self.supervisor = None
        # Between passes nothing is queued, so releasing a pause cannot move the arm.
        if self.robot and not self.busy:
            try:
                if self.robot.held.is_set(): self.robot.resume()
                self.robot.set_scale(1.0)  # back to normal speed
            except Exception as error: self.notice.set(str(error))
    def finish(self, reason):
        self.end_supervision()
        self.auto = False
        self.pause = False
        self.runner = None
        self.lidar_guard = None
        self.run_text.set(reason)
        self.log('program ended', reason=reason)

    def pause_after(self):
        if self.busy:
            self.pause=True; self.run_text.set('Finishing the current pass.')
        elif self.auto:
            self.finish('Stopped before the next pass.')
        self.sync_global_controls()

    def launch_pass(self,snapshot):
        config, runner, guard = deepcopy(self.config), self.runner, self.lidar_guard
        zone = self.lidar.read()[0].state if guard is not None and self.lidar_monitoring() else None
        if self.supervisor and (self.robot.held.is_set() or self.supervisor.level == 2): return
        if uses_sensor(config):
            snapshot = dict(snapshot, **{SENSOR_KEY: 'Object' if LEVEL[self.pico.read_sensor()] else 'Clear'})
        self.check_run_conditions()
        self.repeat = self.quiet and snapshot == self.last_snapshot  # nothing changed since a pass that did nothing
        self.last_snapshot, self.acted = snapshot, False
        first = config['program'][0]
        if first['type'] == 'While':
            label, value, match = condition_result(first, snapshot, zone)
            if not (self.repeat and match): self.log('while condition', condition=first, source=label, value=value, match=match)
            if not match:
                self.finish(f'While ended: {label} is {value}.')
                return
        counts = {name: result['count'] for feed in self.feeds.values() for name, result in feed.results.items()} if snapshot else {}
        if not self.repeat: self.log('pass snapshot', snapshot=snapshot, counts=counts, zone=zone,
                 frame_id={i: f.frame_id for i, f in self.feeds.items()} if snapshot else None)
        if self.logging_error: raise ValueError('Cannot record the pass: '+self.logging_error)
        self.busy=True; self.reset_signals()
        camera = 'Snapshot: '+json.dumps({k.lstrip('@'): v for k, v in snapshot.items()}) if snapshot else 'Camera signals: unused'
        self.snapshot_text.set(f'{camera} | LiDAR at start: {zone or "Off"}')
        self.run_text.set('Running pass')
        generation=self.generation
        def notify(event): self.events.put(('progress',(generation,event),None))
        def work():
            try:
                lidar_checks = {'zone': guard, 'guard': guard} if guard is not None else {}
                count=execute_pass(config,snapshot,runner,notify,**lidar_checks)
                self.events.put(('pass',(generation,count),None))
            except StopProgram as end:
                self.events.put(('program_end', (generation, str(end)), None))
            except Exception as e: self.events.put(('pass',(generation,0),str(e)))
        threading.Thread(target=work,daemon=True).start()

    def halt(self,reason,force_disconnect=False):
        self.end_supervision()
        active=self.busy; self.auto=False; self.pause=False; self.reset_signals(); self.generation+=1
        self.run_text.set(reason); self.notice.set(reason); self.log('stopped',reason=reason)
        if self.runner: self.runner.cancel.set()
        self.runner = None
        self.lidar_guard = None
        if (active or force_disconnect) and self.robot is not None and not self.stopping:
            self.stopping=True; robot=self.robot
            self.robot=None; self.verified.set(False)
            self.notice.set(reason+' Reconnect the robot before running again.')
            def stop():
                error=None
                try: robot.stop()
                except Exception as e: error=str(e)
                finally:
                    try: robot.set_scale(1.0)  # do not leave the controller at the slow speed
                    except Exception: pass
                    try: robot.close()
                    except Exception as e: error=error or str(e)
                    self.events.put(('stop',None,error))
            threading.Thread(target=stop,daemon=True).start()
        self.sync_global_controls()
    def save(self):
        self.editable(); validate_draft(self.config)
        path=filedialog.asksaveasfilename(parent=self.root,defaultextension='.json',initialfile=f'{FILE_STEM}.json')
        if path: save_config(path,self.config); self.notice.set('Project saved.')
    def load(self):
        self.editable()
        if any(f.monitoring or f.camera for f in self.feeds.values()): raise ValueError('Stop all cameras before loading another project.')
        path=filedialog.askopenfilename(parent=self.root,filetypes=[(f'{APP_TITLE} project','*.json')])
        if path:
            self.config=load_config(path); self.feeds={}; self.frozen=None
            self.clear_sample()
            self.show_camera(self.config['areas'][0]['camera'] if self.config['areas'] else 0)
            self.invalidate(); self.refresh(); self.notice.set('Project loaded. Connect the sensors used in Logic and verify the station before starting.')
    def export_log(self):
        path=filedialog.asksaveasfilename(parent=self.root,defaultextension='.jsonl',initialfile=f'{FILE_STEM}-log.jsonl')
        if path:
            if not self.log_path.exists(): raise ValueError('No session log yet.')
            Path(path).write_bytes(self.log_path.read_bytes())
    def process_events(self):
        while True:
            try: kind,data,error=self.events.get_nowait()
            except queue.Empty: break
            if kind in ('connect','job','output_test','disable'):
                self.job=False
                if kind=='connect' and not error: self.robot=data; self.run_text.set('Robot connected. Nothing moves until you click Start program.')
                if error: self.warn(error)
                elif kind == 'disable':
                    self.notice.set('Robot feedback confirms the servos are disabled.')
                    self.log('servos disabled')
                elif kind == 'output_test':
                    channel, level = data
                    self.notice.set(f"{CONVEYOR_OUTPUTS[channel]} readback: {('Low', 'High')[level]}.")
                    self.log('manual conveyor output confirmed', channel=channel, level=level)
            elif kind=='stop':
                self.stopping=False
                if error: self.warn('Robot stop failed: '+error)
            elif kind=='progress':
                generation,event=data
                if generation!=self.generation: continue
                if event['kind']=='condition':
                    result = 'UNKNOWN' if event['match'] is None else str(event['match']).upper()
                    text=f"Row {event['row']+1}: IF {event['signal']} ({event['value']}) → {result}"
                elif event['kind']=='output':
                    text = f"Row {event['row']+1}: DO{event['channel']} readback {('Low', 'High')[event['level']]}."
                else:
                    action=event['action']
                    target=next((p for p in self.config['robot']['points'] if p['id']==action.get('point')),None)
                    if target:
                        pose=', '.join(f'{v:.2f}' for v in target['pose'])
                        text=f"Row {event['row']+1}: {action['type']} to {target['name']} ({pose}) at {event['speed']}% controller speed."
                    else:
                        detail = self.step_detail(action, {})
                        text=f"Row {event['row']+1}: {action['type']} {detail}".rstrip()
                if event['kind']=='action': self.acted=True; self.repeat=False
                self.run_text.set(text)
                if not self.repeat: self.log('execution',event=event)
            elif kind == 'program_end':
                generation, reason = data
                self.busy = False
                if generation == self.generation:
                    self.finish(reason)
            elif kind=='pass':
                generation,count=data; self.busy=False; self.reset_signals()
                for feed in self.feeds.values(): feed.snapshot_floor = feed.frame_id
                if generation!=self.generation: continue
                if error:
                    self.halt('Execution failed: '+error,force_disconnect=True)
                else:
                    self.passes+=1; self.branches+=count; self.quiet=not self.acted and not count
                    if not self.repeat: self.log('pass completed',branches=count)
                    self.count_text.set(f'Passes: {self.passes} | completed IF branches: {self.branches}')
                    if self.pause or self.config['program'][0]['type'] != 'While':
                        self.finish('Pass completed.')
                    else:
                        self.run_text.set('Pass completed. Waiting for the next While check.')
    def camera_failed(self,error):
        # A failed capture invalidates control observations, not the preview image.
        self.monitoring=False; self.policy.reset()
        if self.camera: self.camera.stop_event.set()
        self.camera_note=f'Camera {self.view} error: {error}'
        self.feed.warning=self.camera_note+(' Showing the last received image.' if self.frame is not None else ' No image received.')+' Restart the camera.'
        if (self.auto or self.busy) and self.view in self.needed_cameras():
            self.halt(str(error))
        else: self.notice.set(str(error))
    def update_camera(self):
        shown=self.view
        try:
            for index in [i for i,feed in self.feeds.items() if feed.monitoring]:
                self.view=index; self.poll_camera(index==shown)
        finally:
            self.view=shown
        say(self.camera_warning,'  '.join(feed.warning for feed in self.feeds.values() if feed.warning))
        if self.frame is None or not self.live.winfo_ismapped():
            self.display_signals(); return
        key=(self.view,self.frame_id,self.frozen is not None,str(self.pending_rect),str(self.sample_xy),self.area_tree.selection(),
             str(self.config['areas']),self.monitoring,self.live.canvas.winfo_width(),self.live.canvas.winfo_height())
        if key!=self.drawn: self.drawn=key; self.render()
        else: self.display_signals()

    def poll_camera(self,shown):
        try:
            try: packet=self.camera.messages.get_nowait()
            except queue.Empty: packet=None
            if packet:
                if packet[0]=='error': raise ConnectionError(packet[1])
                _,self.frame,self.frame_id=packet
            elif not self.camera.is_alive():
                raise ConnectionError('Camera stopped sending frames. Restart the camera.')
            if self.frame is None:
                self.feed.warning=f'Waiting for camera {self.view}: no image yet ({time.monotonic()-self.opened_at:.0f} s).'
                return
            profile=self.captured_camera_profile()
            if not self.areas_of(self.view) and self.config['cameras'].get(str(self.view))!=profile:
                self.config['cameras'][str(self.view)]=profile
                if shown: self.frozen=self.pending_rect=None
                self.policy.reset()
            mismatch=self.camera_profile_warning()
            self.feed.warning=mismatch
            if mismatch:
                self.results={}; self.feed.analysed=None; self.policy.reset()
                if shown: self.frozen=self.pending_rect=None
                if (self.auto or (self.busy and not self.stopping)) and self.view in self.needed_cameras():
                    self.halt(mismatch)
            else:
                key=(self.frame_id,str(self.areas_of(self.view)))
                if key!=self.feed.analysed:
                    self.results=analyse(self.frame,self.areas_of(self.view)); self.feed.analysed=key
                frozen=shown and self.frozen is not None
                if not frozen and (not self.auto or self.busy or self.frame_id>self.snapshot_floor):
                    self.policy.observe(self.results,self.frame_id)
        except Exception as error:
            self.camera_failed(error)
    def show_robot_feedback(self, feedback):
        if feedback is None:
            say(self.robot_mode_text,'Robot disconnected' if self.robot is None else 'Robot feedback unavailable')
            say(self.robot_frames_text,'User Frame —  |  Tool Frame —')
            put(self.robot_frames_label,foreground=MUTED)
            say(self.status,'')
            return
        mode, frame = feedback['mode'], feedback['frame']
        user, tool = frame['user'], frame['tool']
        say(self.robot_mode_text,MODES.get(mode, f'Robot mode {mode}'))
        say(self.robot_frames_text,f'User Frame {user}  |  Tool Frame {tool}')
        put(self.robot_frames_label,foreground=BLUE if (user, tool) == (0, 0) else AMBER)
        pose = ', '.join(f'{value:.2f}' for value in feedback['pose'])
        say(self.status,f"{feedback['source'].upper()} {feedback['host']} | TCP: {pose} | DI: {feedback['di']} DO: {feedback['do']}")
    def tick(self):
        try:
            if not self.refresh_screen(): return
        except Exception as error:
            self.unexpected(type(error),error,error.__traceback__)
        self.after=self.root.after(80,self.tick)

    def refresh_screen(self):
        status = None
        try:
            if self.supervisor and self.supervisor.failed:
                self.halt(self.supervisor.failed, force_disconnect=True)
            self.process_events()
            self.update_lidar()
            for feed in self.feeds.values():
                if feed.camera and not feed.camera.is_alive() and not feed.monitoring: feed.camera=None
            self.update_camera()
            # Read the pause flag on both sides of the status so a resume cannot race the check.
            was_held = bool(self.robot and self.robot.held.is_set())
            try:
                if self.robot is not None:
                    status = self.robot.status()
            except Exception as error:
                # Report a lost connection once, without resetting camera signals every tick.
                if self.auto or self.busy:
                    self.halt(str(error), force_disconnect=True)
                else:
                    robot, self.robot = self.robot, None
                    self.verified.set(False); robot.close()
                    self.notice.set(f'{error} Reconnect the robot.')
            self.show_robot_feedback(status)
            held = was_held or bool(self.robot and self.robot.held.is_set())
            if status is not None and self.auto and status['mode'] not in ((5,7,10) if self.busy or held else (5,)):
                raise RuntimeError('Robot state changed: '+MODES.get(status['mode'],str(status['mode'])))
            if self.auto and not self.busy and not self.stopping and not held:
                signals = referenced_signals(self.config)
                try: snapshot=self.signal_snapshot(signals) if signals else {}
                except ValueError as e: self.run_text.set(str(e))
                else: self.launch_pass(snapshot)
        except Exception as e:
            if self.auto or self.busy:
                self.halt(str(e))
            else: self.notice.set(str(e))
            self.reset_signals(); self.results={}; self.display_signals()
        if self.pico:
            # Full LED brightness whenever the servos are on, including a LiDAR pause.
            self.pico.led = status is not None and status['mode'] not in (1, 2, 4, 9)
            self.pico.monitor = self.lidar
            safety = self.safety
            self.pico.sensor_on = safety['sensor_on']
            self.pico.danger_cm, self.pico.warning_cm = safety['sensor_danger_cm'], safety['sensor_warning_cm']
            self.pico.rules = tuple(safety[key] for key in RULES)
        say(self.sensor_text,'Live reading: ' + self.sensor_summary())
        self.beam.update_view(self.safety['sensor_danger_cm'], self.safety['sensor_warning_cm'],
                              self.pico.distance if self.sensor_reading() else None, self.auto or self.busy)
        self.last_status = status
        self.update_banner(status)
        self.update_nav()
        self.sync_global_controls()
        if self.closing:
            if not self.busy and not self.stopping and not self.job:
                if not any(w and w.is_alive() for w in (*[f.camera for f in self.feeds.values()], self.lidar)):
                    if self.pico and self.pico.ident: self.pico.join(timeout=2)  # turn LED and buzzer off
                    if self.robot: self.robot.close()
                    self.root.destroy(); return False
        return True
    def current_camera_signals(self):
        result={}
        for area in self.config['areas']:
            feed=self.feeds.get(area['camera'])
            live=(feed is not None and feed.monitoring and feed.policy.frame_id is not None
                  and not (self.frozen is not None and area['camera']==self.view))
            result[area['name']]=feed.policy.signals.get(area['name']) if live else None
        return result
    def display_signals(self):
        lines, summary = [], []
        signals = self.current_camera_signals()
        for area in self.config['areas']:
            name, threshold, camera = area['name'], area['min_pixels'], area['camera']
            result = self.feeds[camera].results.get(name) if camera in self.feeds else None
            value = 'Unknown' if signals[name] is None else str(signals[name])
            count = result['count'] if result else '—'
            row = (camera, str(area['rect']), count, threshold, value)
            if self.shown_rows.get(name) != row and self.area_tree.exists(name):
                self.area_tree.item(name, values=row); self.shown_rows[name] = row
            lines.append(f'{name} (camera {camera}): {value} | matching pixels {count} / minimum {threshold}')
            summary.append(f'{name} = {value}')
        say(self.run_signals, '\n'.join(lines))
        say(self.logic_signals, 'Camera signals: ' + ('  |  '.join(summary) if summary else 'Add a monitoring area'))
    def render(self):
        picture=(self.frozen if self.frozen is not None else self.frame).copy()
        mismatch = self.camera_profile_warning()
        if not mismatch:
            for a in self.areas_of(self.view):
                x0,y0,x1,y1=a['rect']; signal=self.policy.signals.get(a['name']); colour=(40,160,40) if signal==1 else (0,130,240)
                cv2.rectangle(picture,(x0,y0),(x1-1,y1-1),colour,2); cv2.putText(picture,a['name'],(x0,max(15,y0-5)),cv2.FONT_HERSHEY_SIMPLEX,.5,colour,1)
        if self.pending_rect:
            x0,y0,x1,y1=self.pending_rect; cv2.rectangle(picture,(x0,y0),(x1-1,y1-1),(255,100,0),2)
        self.live.show(cv2.cvtColor(picture,cv2.COLOR_BGR2RGB))
        self.draw_sample()
        selection=self.area_tree.selection(); name=selection[0] if selection and selection[0] in self.results else next(iter(self.results),None)
        if name in self.results: self.mask.show(self.results[name]['mask'])
        elif mismatch: self.mask.clear('Saved camera profile required for signals')
        else: self.mask.clear('Draw and add an area')
        self.display_signals()
    def close(self):
        self.closing=True; self.halt('Closing application')
        for feed in self.feeds.values():
            feed.monitoring=False
            if feed.camera: feed.camera.stop_event.set()
        if self.lidar: self.lidar.stop_event.set()
        self.stop_pico()


def main():
    root=tk.Tk(); VisionPickApp(root)
    root.mainloop()


if __name__=='__main__': main()
