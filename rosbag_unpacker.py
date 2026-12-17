#!/usr/bin/env python3
"""Desktop file picker and exporter for ROS 2 recordings."""

import argparse
import os
from pathlib import Path
import queue
import subprocess
import sys
from threading import Event, Thread
import tkinter as tk
from tkinter import filedialog, ttk
from tkinter import font
from urllib.parse import unquote, urlsplit

try:
    from rosbag_unpack import ExportCancelled, export_bag, inspect_bags
except ImportError as error:
    sys.exit(f'Load ROS 2 before starting the unpacker (source /opt/ros/humble/setup.bash). {error}')


def local_bag_path(text):
    path = text.strip()
    if not path:
        raise ValueError('Enter a bag file or folder path.')
    if path.lower().startswith('file:'):
        uri = urlsplit(path)
        if uri.netloc.lower() not in {'', 'localhost'} or not uri.path.startswith('/'):
            raise ValueError('Enter a local file or folder path.')
        path = unquote(uri.path)
    return Path(path).expanduser()


def table(parent, columns, height):
    frame = ttk.Frame(parent, style='Card.TFrame')
    frame.columnconfigure(0, weight=1)
    frame.rowconfigure(0, weight=1)
    view = ttk.Treeview(frame, columns=[column[0] for column in columns],
                         show='headings', height=height)
    for name, label, width in columns:
        count = name == 'count'
        view.heading(name, text=label, anchor='e' if count else 'w')
        view.column(name, width=width, minwidth=65, stretch=name in {'bag', 'topic'},
                    anchor='e' if count else 'w')
    view.grid(row=0, column=0, sticky='nsew')
    scrollbar = ttk.Scrollbar(frame, command=view.yview)
    scrollbar.grid(row=0, column=1, sticky='ns')
    view.configure(yscrollcommand=scrollbar.set)
    return frame, view


class UnpackerApp:
    def __init__(self, root):
        self.root = root
        self.jobs = queue.Queue()
        self.stop = Event()
        self.busy = False
        self.exporting = False
        self.closing = False
        self.bags = {}
        self.selected_source = None
        self.results = []
        self.destination = Path.home() / 'rosbag_exports'
        self.bags_dir = Path(os.environ.get('ROSBAG_UNPACKER_BAGS_DIR', Path.home())).expanduser()
        root.title('ROS 2 Bag Unpacker')
        root.geometry('1030x740')
        root.minsize(820, 650)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.style()
        self.build()
        self.refresh()
        self.root.after(80, self.receive)

    def style(self):
        style = ttk.Style(self.root)
        style.theme_use('clam')
        families = set(font.families(self.root))
        family = 'Inter' if 'Inter' in families else 'DejaVu Sans'
        self.font_family = family
        default = font.nametofont('TkDefaultFont')
        default.configure(family=family, size=10)
        style.configure('.', font=default, foreground='#142533', background='#edf2f4')
        style.configure('Card.TFrame', background='#ffffff')
        style.configure('Card.TLabel', background='#ffffff')
        style.configure('Card.TRadiobutton', background='#ffffff')
        style.configure('Section.TLabel', background='#ffffff', font=(family, 12, 'bold'))
        style.configure('Secondary.TLabel', background='#ffffff', foreground='#4b6371')
        style.configure('TButton', padding=(13, 7), background='#e6eef1', bordercolor='#d3dfe4')
        style.map('TButton', background=[('active', '#d9e8ed')])
        style.configure('Accent.TButton', background='#08776f', foreground='#ffffff',
                        bordercolor='#08776f', font=(family, 10, 'bold'))
        style.map('Accent.TButton', background=[('disabled', '#dbe5e9'), ('active', '#08635f')],
                  foreground=[('disabled', '#607782'), ('!disabled', '#ffffff')])
        style.configure('Treeview', rowheight=29, background='#ffffff', fieldbackground='#ffffff',
                        bordercolor='#d3dfe4', lightcolor='#d3dfe4', darkcolor='#d3dfe4')
        style.configure('Treeview.Heading', background='#e8eff2', padding=(8, 6))
        style.map('Treeview', background=[('selected', '#d0ebe7')], foreground=[('selected', '#123f3e')])
        style.configure('Horizontal.TProgressbar', background='#13867e', troughcolor='#dce8ec')
        self.root.configure(background='#edf2f4')

    def build(self):
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)
        heading = tk.Frame(self.root, background='#112c3a', padx=27, pady=19)
        heading.grid(row=0, column=0, sticky='ew')
        tk.Label(heading, text='ROS 2 Bag Unpacker', anchor='w', background='#112c3a',
                 foreground='#ffffff', font=(self.font_family, 21, 'bold')).pack(anchor='w')
        tk.Label(heading, text='Inspect and extract ROS 2 recordings', anchor='w', background='#112c3a',
                 foreground='#b8d6dd').pack(anchor='w', pady=(5, 0))

        panels = ttk.Frame(self.root, padding=(21, 17))
        panels.grid(row=1, column=0, sticky='nsew')
        panels.columnconfigure(0, weight=1)
        panels.rowconfigure(1, weight=1)

        source = ttk.Frame(panels, padding=14, style='Card.TFrame')
        source.grid(row=0, column=0, sticky='ew', pady=(0, 12))
        source.columnconfigure(0, weight=1)
        ttk.Label(source, text='Source recording', style='Section.TLabel').grid(row=0, column=0, sticky='w')
        self.file_button = ttk.Button(source, text='Open file…', command=self.choose_file)
        self.file_button.grid(row=0, column=1, padx=(10, 6))
        self.folder_button = ttk.Button(source, text='Open folder…', command=self.choose_folder)
        self.folder_button.grid(row=0, column=2, sticky='ew')
        self.source_text = tk.StringVar()
        self.source_entry = ttk.Entry(source, textvariable=self.source_text)
        self.source_entry.grid(row=1, column=0, columnspan=2, sticky='ew', padx=(0, 6), pady=(8, 0))
        self.source_entry.bind('<Return>', self.load_path)
        self.load_button = ttk.Button(source, text='Load path', command=self.load_path)
        self.load_button.grid(row=1, column=2, sticky='ew', pady=(8, 0))

        catalog = ttk.Frame(panels, padding=14, style='Card.TFrame')
        catalog.grid(row=1, column=0, sticky='nsew')
        catalog.columnconfigure(0, weight=1)
        catalog.rowconfigure(3, weight=1)
        ttk.Label(catalog, text='Bags to extract', style='Section.TLabel').grid(row=0, column=0, sticky='w')
        bag_frame, self.bag_table = table(catalog, (('bag', 'Bag', 470), ('type', 'Detected type', 140),
                                                   ('count', 'Messages', 95), ('duration', 'Duration', 100)), 4)
        bag_frame.grid(row=1, column=0, sticky='ew', pady=(8, 12))
        self.bag_table.bind('<<TreeviewSelect>>', self.show_topics)
        ttk.Label(catalog, text='Topics in selected bags', style='Section.TLabel').grid(row=2, column=0, sticky='w')
        topic_frame, self.topic_table = table(catalog, (('topic', 'Topic', 500), ('kind', 'Extract as', 160),
                                                        ('count', 'Messages', 90)), 6)
        topic_frame.grid(row=3, column=0, sticky='nsew', pady=(8, 0))

        footer = ttk.Frame(panels, padding=14, style='Card.TFrame')
        footer.grid(row=2, column=0, sticky='ew', pady=(12, 0))
        footer.columnconfigure(0, weight=1)
        self.destination_text = tk.StringVar(value=str(self.destination))
        ttk.Label(footer, text='Export folder', style='Section.TLabel').grid(row=0, column=0, sticky='w')
        ttk.Label(footer, textvariable=self.destination_text, style='Secondary.TLabel',
                  wraplength=570).grid(row=1, column=0, sticky='w', pady=(3, 7))
        self.destination_button = ttk.Button(footer, text='Change…', command=self.choose_destination)
        self.destination_button.grid(row=0, column=1, rowspan=2, padx=(8, 0))

        format_row = ttk.Frame(footer, style='Card.TFrame')
        format_row.grid(row=2, column=0, columnspan=4, sticky='w', pady=(0, 8))
        ttk.Label(format_row, text='Telemetry export', style='Card.TLabel').pack(side='left', padx=(0, 12))
        self.telemetry_format = tk.StringVar(value='jsonl')
        self.format_buttons = []
        for label, value in (('JSON Lines', 'jsonl'), ('Combined CSV', 'csv')):
            button = ttk.Radiobutton(format_row, text=label, value=value, variable=self.telemetry_format,
                                     command=self.show_topics, style='Card.TRadiobutton')
            button.pack(side='left', padx=(0, 12))
            self.format_buttons.append(button)

        self.progress = ttk.Progressbar(footer)
        self.progress.grid(row=3, column=0, columnspan=4, sticky='ew', pady=(1, 8))
        self.status = tk.StringVar(value='Paste a recording path or browse for a file or folder.')
        ttk.Label(footer, textvariable=self.status, style='Secondary.TLabel',
                  wraplength=440).grid(row=4, column=0, sticky='w')
        self.open_button = ttk.Button(footer, text='Open exports', command=self.open_exports)
        self.open_button.grid(row=4, column=1, padx=(8, 0))
        self.cancel_button = ttk.Button(footer, text='Cancel', command=self.cancel)
        self.cancel_button.grid(row=4, column=2, padx=(8, 0))
        self.export_button = ttk.Button(footer, text='Extract selected', command=self.extract, style='Accent.TButton')
        self.export_button.grid(row=4, column=3, padx=(8, 0))

    def pick_start(self):
        if self.selected_source is not None:
            return self.selected_source.parent
        return self.bags_dir if self.bags_dir.is_dir() else Path.home()

    def choose_file(self):
        path = filedialog.askopenfilename(parent=self.root, initialdir=self.pick_start(),
                                          filetypes=[('ROS 2 bags', 'metadata.yaml *.db3 *.mcap'),
                                                     ('All files', '*')])
        if path:
            self.inspect(Path(path))

    def choose_folder(self):
        path = filedialog.askdirectory(parent=self.root, initialdir=self.pick_start(), mustexist=True)
        if path:
            self.inspect(Path(path))

    def load_path(self, _event=None):
        if self.busy:
            return
        try:
            path = local_bag_path(self.source_text.get())
        except (ValueError, RuntimeError) as error:
            self.status.set(str(error))
            return
        self.inspect(path)

    def choose_destination(self):
        initial = self.destination if self.destination.is_dir() else self.destination.parent
        path = filedialog.askdirectory(parent=self.root, initialdir=initial)
        if path:
            self.destination = Path(path)
            self.destination_text.set(path)

    def launch(self, job, exporting=False):
        self.busy = True
        self.exporting = exporting
        self.stop.clear()
        self.refresh()

        def run():
            try:
                job()
            except ExportCancelled:
                self.jobs.put(('status', 'Extraction cancelled. Completed exports are available.'))
            except Exception as error:
                self.jobs.put(('status', str(error)))
            finally:
                self.jobs.put(('done', None))

        Thread(target=run, daemon=True).start()

    def inspect(self, path):
        self.status.set('Reading bag metadata…')
        self.source_text.set(str(path))
        self.bags.clear()
        self.bag_table.delete(*self.bag_table.get_children())
        self.topic_table.delete(*self.topic_table.get_children())
        self.progress.configure(value=0)

        def read():
            bags, skipped = inspect_bags(path)
            self.jobs.put(('bags', (path, bags, len(skipped))))

        self.launch(read)

    def show_topics(self, _event=None):
        self.topic_table.delete(*self.topic_table.get_children())
        telemetry_label = 'Combined CSV' if self.telemetry_format.get() == 'csv' else 'JSONL'
        outputs = {'Driver controls': 'CSV', 'Voice': 'WAV / audio metadata',
                   'CARLA telemetry': telemetry_label, 'Camera': 'Image frames', 'LiDAR': 'PCD frames'}
        selected = self.bag_table.selection()
        for item in selected:
            bag = self.bags.get(item)
            if bag is None:
                continue
            exported = bag.export_topics
            for topic in bag.topics:
                title = topic.name if len(selected) == 1 else f'{self.bag_table.set(item, "bag")}  ·  {topic.name}'
                output = 'Empty' if not topic.count else 'Unsupported'
                if topic.name in exported:
                    output = outputs[topic.category]
                elif topic.count and topic.category == 'Voice':
                    output = 'Duplicate audio'
                self.topic_table.insert('', 'end', values=(title, output, f'{topic.count:,}'))
        self.refresh()

    def extract(self):
        bags = [self.bags[item] for item in self.bag_table.selection() if self.bags[item].export_topics]
        if not bags:
            return
        destination = self.destination
        telemetry_format = self.telemetry_format.get()
        self.results = []
        self.progress.configure(value=0)
        total = sum(sum(topic.count for topic in bag.export_topics.values()) for bag in bags)

        def unpack():
            completed = 0
            for index, bag in enumerate(bags, start=1):
                label = f'Extracting bag {index} of {len(bags)}'

                def progress(done, _bag_total):
                    self.jobs.put(('progress', (completed + done, total, label)))

                folder = export_bag(bag, destination, telemetry_format=telemetry_format,
                                    on_progress=progress, cancelled=self.stop.is_set)
                completed += sum(topic.count for topic in bag.export_topics.values())
                self.jobs.put(('saved', folder))
            noun = 'bag' if len(bags) == 1 else 'bags'
            self.jobs.put(('status', f'Extracted {len(bags)} {noun} to {destination}'))

        self.launch(unpack, exporting=True)

    def receive(self):
        while True:
            try:
                kind, value = self.jobs.get_nowait()
            except queue.Empty:
                break
            if kind == 'bags':
                self.selected_source, bags, skipped_count = value
                base = self.selected_source.resolve()
                if not base.is_dir():
                    base = base.parent
                collection = len(bags) > 2 and not (base / 'session.json').is_file()
                if collection:
                    bags.sort(key=lambda bag: (bool(bag.export_topics), bag.start_ns), reverse=True)
                select = []
                for index, bag in enumerate(bags):
                    item = str(index)
                    label = os.path.relpath(bag.path, base)
                    if label == '.':
                        label = bag.path.name
                    self.bags[item] = bag
                    count = sum(topic.count for topic in bag.topics)
                    self.bag_table.insert('', 'end', iid=item,
                                          values=(label, bag.kind, f'{count:,}', f'{bag.duration_ns / 1e9:.1f} s'))
                    if bag.export_topics:
                        select.append(item)
                self.bag_table.selection_set([] if collection else select)
                self.show_topics()
                status = f'Found {len(bags)} bags. Select the bags to extract.' if select else 'No supported data found.'
                if skipped_count:
                    status += f' Skipped {skipped_count} unreadable bag folders.'
                self.status.set(status)
            elif kind == 'progress':
                done, total, label = value
                self.progress.configure(maximum=max(1, total), value=done)
                if not self.stop.is_set():
                    self.status.set(f'{label}  ·  {done:,} / {total:,} messages')
            elif kind == 'saved':
                self.results.append(value)
            elif kind == 'status':
                self.status.set(value)
            elif kind == 'done':
                self.busy = self.exporting = False
                if self.closing:
                    self.root.destroy()
                    return
                self.refresh()
        self.root.after(80, self.receive)

    def refresh(self):
        for button in (self.file_button, self.folder_button, self.load_button, self.destination_button,
                       *self.format_buttons):
            button.configure(state='disabled' if self.busy else 'normal')
        self.source_entry.configure(state='readonly' if self.busy else 'normal')
        selected = any(item in self.bags and self.bags[item].export_topics for item in self.bag_table.selection())
        self.export_button.configure(state='normal' if selected and not self.busy else 'disabled')
        self.cancel_button.configure(state='normal' if self.exporting and not self.stop.is_set() else 'disabled')
        self.open_button.configure(state='normal' if self.results else 'disabled')

    def cancel(self):
        self.stop.set()
        self.status.set('Cancelling extraction…')
        self.refresh()

    def close(self):
        if self.busy:
            self.closing = True
            self.cancel()
        else:
            self.root.destroy()

    def open_exports(self):
        path = self.results[0] if len(self.results) == 1 else self.results[0].parent
        try:
            subprocess.Popen(['xdg-open', str(path)])
        except OSError as error:
            self.status.set(str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', nargs='?', help='bag file or folder containing recordings')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--list', action='store_true', help='show detected bags and topics in the terminal')
    mode.add_argument('--output', type=Path, help='extract to this directory without opening the app')
    parser.add_argument('--telemetry-format', choices=('jsonl', 'csv'), default='jsonl',
                        help='vehicle telemetry format for --output (default: jsonl)')
    args = parser.parse_args()
    if args.list or args.output:
        if not args.source:
            parser.error('supply a source with --list or --output')
        try:
            bags, skipped = inspect_bags(args.source)
            for path, reason in skipped:
                print(f'Skipped {path}: {reason}', file=sys.stderr)
            for bag in bags:
                print(f'{bag.kind}: {bag.path}')
                if args.list:
                    for topic in bag.topics:
                        print(f'  {topic.count:>8,}  {topic.category:<16}  {topic.name}')
                elif bag.export_topics:
                    print(f'  Extracted to {export_bag(bag, args.output, telemetry_format=args.telemetry_format)}')
            if args.output and not any(bag.export_topics for bag in bags):
                parser.error('no supported messages in the selected bags')
        except (OSError, RuntimeError, ValueError) as error:
            parser.error(str(error))
        return
    try:
        root = tk.Tk(className='RosbagUnpacker')
    except tk.TclError as error:
        parser.error(f'The desktop app needs a graphical session. Use --list or --output here. {error}')
    app = UnpackerApp(root)
    if args.source:
        app.inspect(Path(args.source).expanduser())
    root.mainloop()


if __name__ == '__main__':
    main()
