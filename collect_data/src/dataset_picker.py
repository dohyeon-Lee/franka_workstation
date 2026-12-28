"""Choose a recording destination before starting any hardware processes."""
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import re

RESERVED = {'calibration', 'collection_sessions', 'connection_checks', 'teleassist'}
NAME = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,95}')


@dataclass(frozen=True)
class Dataset:
    name: str
    prompt: str
    success: int
    failure: int


def read_dataset(folder):
    """Only recognize split LeRobot datasets, never arbitrary project folders."""
    if (not NAME.fullmatch(folder.name) or folder.name in RESERVED or
            folder.is_symlink() or not folder.is_dir()):
        return None
    counts = [0, 0]
    latest = None
    for i, outcome in enumerate(('success', 'failure')):
        meta = folder/outcome/'lerobot/meta'
        if meta.resolve() != meta:
            return None
        info = meta/'info.json'
        if not info.is_file() or info.is_symlink():
            continue
        counts[i] = int(json.loads(info.read_text())['total_episodes'])
        files = sorted((meta/'episodes').glob('chunk-*/file-*.parquet'))
        if files and not files[-1].is_symlink():
            latest = max(filter(None, (latest, files[-1])), key=lambda p: p.stat().st_mtime_ns)
    if latest is None:
        return None
    import pyarrow.parquet as pq
    tasks = pq.read_table(latest, columns=['tasks'])['tasks'][-1].as_py()
    return Dataset(folder.name, tasks[0] if tasks else '', *counts)


def selection(params, name, prompt, new):
    name, prompt = name.strip(), prompt.strip()
    if not NAME.fullmatch(name) or name in RESERVED or '..' in name or '--' in name or name.endswith('.'):
        raise ValueError('Use a unique folder name with letters, numbers, underscores, dots or hyphens.')
    if not prompt or not prompt.isprintable():
        raise ValueError('Enter a language instruction for the new recordings.')
    folder = Path(params['dataset_root'])/name
    # An interrupted first launch may leave an empty directory with no metadata.
    if new and (folder.is_symlink() or (folder.exists() and
            (not folder.is_dir() or any(folder.iterdir())))):
        raise ValueError('This folder already exists. Select it from the list to append recordings.')
    if not new and read_dataset(folder) is None:
        raise ValueError('This folder is no longer available. Select another dataset.')
    return dict(params, dataset_name=name, language_instruction=prompt, lerobot_repo_id='local/'+name)


def move_to_trash(root, item):
    folder = root/item.name
    if read_dataset(folder) != item or any(p.name not in ('success','failure') for p in folder.iterdir()):
        raise ValueError('Folder changed or contains other files. Nothing moved.')
    trash = root/'.trash'
    if trash.is_symlink():
        raise ValueError('Cannot use a linked trash folder.')
    trash.mkdir(exist_ok=True)
    target = trash/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+item.name)
    folder.rename(target)
    return target


class Picker:
    def __init__(self, window, params, validate, last_name):
        import tkinter as tk
        from tkinter import ttk
        self.window, self.params, self.validate = window, params, validate
        self.root = Path(params['dataset_root']).resolve()
        self.result = None
        self.name, self.prompt, self.search = tk.StringVar(), tk.StringVar(), tk.StringVar()
        self.selected = None
        self.deleted = []
        window.title('Demo Collection  /  Dataset')
        window.geometry('940x690')
        window.minsize(790, 570)
        window.configure(bg='#f3f5f7')
        window.bind('<Escape>', lambda _: window.destroy())
        style = ttk.Style(window)
        style.theme_use('clam')
        style.configure('.', font=('DejaVu Sans', 11), background='#f3f5f7', foreground='#17212b')
        style.configure('TButton', padding=(12, 7))
        style.configure('Primary.TButton', background='#12664f', foreground='white')
        style.map('Primary.TButton', background=[('active','#084c3b')])
        style.configure('TEntry', padding=8, fieldbackground='white')
        body = ttk.Frame(window, padding=24)
        body.pack(fill='both', expand=True)
        header = ttk.Frame(body)
        header.pack(fill='x')
        ttk.Label(header, text='Collection dataset', font=('DejaVu Sans', 19, 'bold')).pack(side='left')
        ttk.Button(header, text='+ New folder', command=self.new).pack(side='right')
        fields = ttk.Frame(body)
        fields.pack(fill='x', pady=(18, 6))
        fields.columnconfigure(1, weight=1)
        self.mode = ttk.Label(fields, text='Folder')
        self.mode.grid(row=0, column=0, sticky='w')
        ttk.Label(fields, text='Language instruction').grid(row=0, column=1, sticky='w')
        self.entry = ttk.Entry(fields, textvariable=self.name, width=25)
        self.entry.grid(row=1, column=0, sticky='ew', padx=(0,12), pady=5)
        self.instruction = ttk.Entry(fields, textvariable=self.prompt)
        self.instruction.grid(row=1, column=1, sticky='ew')
        ttk.Label(body, text='Changes apply only to new episodes. Existing recordings keep their instructions.',
                  foreground='#546779').pack(anchor='w')
        tools = ttk.Frame(body)
        tools.pack(fill='x', pady=(18,8))
        ttk.Label(tools, text='Existing folders', font=('DejaVu Sans',12,'bold')).pack(side='left')
        self.undo = ttk.Button(tools, text='Undo delete', command=self.restore)
        ttk.Entry(tools, textvariable=self.search, width=23).pack(side='right')
        ttk.Label(tools, text='Search  ').pack(side='right')
        panel = ttk.Frame(body)
        panel.pack(fill='both',expand=True)
        self.canvas = tk.Canvas(panel, bg='white', highlightthickness=0)
        bar = ttk.Scrollbar(panel, command=self.canvas.yview)
        bar.pack(side='right',fill='y')
        self.canvas.configure(yscrollcommand=bar.set)
        self.canvas.pack(side='left',fill='both',expand=True)
        self.rows = tk.Frame(self.canvas,bg='white')
        item = self.canvas.create_window(0,0,window=self.rows,anchor='nw')
        self.rows.bind('<Configure>',lambda _:self.canvas.configure(scrollregion=self.canvas.bbox('all')))
        self.canvas.bind('<Configure>',lambda e:self.canvas.itemconfigure(item,width=e.width))
        for button,delta in [(4,-1),(5,1)]:
            window.bind(f'<Button-{button}>',lambda _,d=delta:self.canvas.yview_scroll(d,'units'))
        self.message = ttk.Label(body, foreground='#a32b26', wraplength=730)
        self.message.pack(anchor='w', pady=(8,4))
        bottom = ttk.Frame(body)
        bottom.pack(fill='x')
        ttk.Button(bottom,text='Start session',style='Primary.TButton',command=self.start).pack(side='right')
        ttk.Button(bottom,text='Cancel',command=window.destroy).pack(side='right',padx=10)
        ttk.Label(bottom,text='Starting moves Franka to HOME. Clear the workspace and support GELLO.',
                  wraplength=480,foreground='#754609').pack(side='left')
        self.search.trace_add('write',lambda *_:self.render(reset=True))
        self.items = {}
        self.scan()
        if last_name in self.items:
            self.select(self.items[last_name])
        else:
            self.new()
            default = params.get('dataset_name','')
            if default and not (self.root/default).exists():
                self.name.set(default)
                self.prompt.set(params.get('language_instruction',''))

    def scan(self):
        self.items.clear()
        if self.root.is_dir():
            for folder in sorted(self.root.iterdir(), key=lambda p:p.name.lower()):
                try:
                    item = read_dataset(folder)
                    if item:
                        self.items[item.name] = item
                except (OSError, ValueError, KeyError, TypeError, IndexError):
                    self.message.configure(text=f'Cannot read metadata for {folder.name}. Folder skipped.')
        self.render()

    def render(self, reset=False):
        import tkinter as tk
        position = 0 if reset else self.canvas.yview()[0]
        for row in self.rows.winfo_children():
            row.destroy()
        query = self.search.get().strip().casefold()
        for item in self.items.values():
            if query not in (item.name+' '+item.prompt).casefold():
                continue
            active = self.selected == item.name
            color = '#dcf4e9' if active else 'white'
            row = tk.Frame(self.rows, bg=color, padx=12, pady=8)
            row.pack(fill='x',pady=(0,1))
            row.columnconfigure(0,weight=1)
            title = tk.Label(row,text=item.name,anchor='w',bg=color,fg='#115c46' if active else '#17212b',
                             font=('DejaVu Sans',11,'bold'),width=1)
            title.grid(row=0,column=0,sticky='ew')
            counts = tk.Label(row,text=f'{item.success} success  /  {item.failure} failure',
                              bg=color,fg='#43566a',font=('DejaVu Sans',10))
            counts.grid(row=0,column=1,sticky='e')
            subtitle = tk.Label(row,text=item.prompt,bg=color,fg='#526477',anchor='w',width=1,
                                font=('DejaVu Sans',10))
            subtitle.grid(row=1,column=0,columnspan=2,sticky='ew')
            for widget in (row,title,counts,subtitle):
                widget.configure(cursor='hand2')
                widget.bind('<Button-1>',lambda _,entry=item:self.select(entry))
            tk.Button(row,text='Delete',fg='#af2d25',bg=color,relief='flat',highlightthickness=0,
                      cursor='hand2',command=lambda entry=item:self.delete(entry)).grid(
                          row=0,column=2,rowspan=2,padx=(18,0))
        if not self.rows.winfo_children():
            tk.Label(self.rows,text='No matching datasets. Use + New folder to create one.',
                     bg='white',pady=22).pack()
        self.canvas.yview_moveto(position)

    def select(self,item):
        self.message.configure(text='')
        self.selected = item.name
        self.name.set(item.name)
        self.prompt.set(item.prompt)
        self.entry.configure(state='readonly')
        self.mode.configure(text='Selected folder')
        self.render()

    def new(self):
        self.message.configure(text='')
        self.selected = None
        self.entry.configure(state='normal')
        self.mode.configure(text='New folder name')
        self.name.set('')
        self.prompt.set('')
        self.entry.focus_set()
        self.render()

    def delete(self,item):
        from tkinter import messagebox
        if not messagebox.askyesno('Delete dataset?',
                f'Move "{item.name}" and all {item.success+item.failure} episodes to the local trash?\n\n'
                'You can undo this here. Uploaded copies are unaffected.',
                parent=self.window,default='no',icon='warning'):
            return
        try:
            target = move_to_trash(self.root,item)
        except (ValueError,OSError) as exc:
            self.message.configure(text=str(exc))
            return
        self.deleted.append((item,target))
        self.undo.pack(side='left',padx=12)
        if self.selected == item.name:
            self.new()
        self.scan()
        self.message.configure(text=f'Moved {item.name} to {self.root}/.trash')

    def restore(self):
        item,target = self.deleted[-1]
        folder = self.root/item.name
        if folder.exists() or folder.is_symlink():
            self.message.configure(text='Folder name already in use. Cannot restore.')
            return
        try:
            target.rename(folder)
        except OSError as exc:
            self.message.configure(text=str(exc))
            return
        self.deleted.pop()
        if not self.deleted:
            self.undo.pack_forget()
        self.search.set('')
        self.scan()
        self.message.configure(text=f'Restored {item.name}.')

    def start(self):
        try:
            params = selection(self.params,self.name.get(),self.prompt.get(),self.selected is None)
            self.validate(params)
        except (ValueError,OSError,KeyError) as exc:
            self.message.configure(text=str(exc))
            return
        self.result = params
        self.window.destroy()


def choose_dataset(params, validate, cache):
    import tkinter as tk
    window = tk.Tk()
    last_name = cache.read_text().strip() if cache.is_file() else params.get('dataset_name')
    picker = Picker(window,params,validate,last_name)
    window.mainloop()
    if picker.result:
        cache.write_text(picker.result['dataset_name'])
    return picker.result
