#!/usr/bin/env python3
"""Monitor window of the bin-picking task, with two tabs.

Behaviour tree: the nodes of the running tree with their status (RUNNING, SUCCESS, FAILURE), the
path to the node being executed and a log of the status changes. Nodes reset to IDLE keep the
colour of their last result, lighter.
    /bin_picking/bt_structure (std_msgs/String, JSON)  nodes of the tree, published by the executor
    /bin_picking/bt_status    (std_msgs/String, JSON)  status changes

Part selection: the last choice of the part selector. The parts of the bin with the rules that
rejected some of them, the candidates with their score, and the trained decision tree with the
path of the selected candidate from the root to its leaf.
    /bin_picking/part_selection (std_msgs/String, JSON)
"""
import json
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

STATUS_COLOURS = {'RUNNING': '#ffd84d', 'SUCCESS': '#7ad67a', 'FAILURE': '#f07070', 'SKIPPED': '#c8c8c8'}
LAST_COLOURS = {'SUCCESS': '#dff3df', 'FAILURE': '#f9dcdc', 'SKIPPED': '#eeeeee'}
PATH_COLOUR = '#ff8c1a'
MAX_LOG = 300


class Listener(Node):
    """Puts every message of the monitored topics in a queue read by the window."""

    def __init__(self, inbox):
        super().__init__('bt_viewer')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/bin_picking/bt_structure', lambda m: inbox.put(('structure', m.data)), latched)
        self.create_subscription(String, '/bin_picking/bt_status', lambda m: inbox.put(('status', m.data)), 200)
        self.create_subscription(String, '/bin_picking/part_selection',
                                 lambda m: inbox.put(('selection', m.data)), latched)


class TreeTab:
    """Behaviour tree tab: tree view of the nodes, current path and log of status changes."""

    def __init__(self, parent):
        self.frame = ttk.Frame(parent)
        top = ttk.Frame(self.frame)
        top.pack(fill='x', padx=6, pady=4)
        self.title = ttk.Label(top, text='Waiting for a tree...', font=('TkDefaultFont', 11, 'bold'))
        self.title.pack(side='left')
        self.follow = tk.BooleanVar(value=True)
        ttk.Checkbutton(top, text='Follow the running node', variable=self.follow).pack(side='right')
        self.current = ttk.Label(self.frame, text='', foreground='#8a5a00', wraplength=900, justify='left')
        self.current.pack(fill='x', padx=6)

        panes = ttk.PanedWindow(self.frame, orient='vertical')
        panes.pack(fill='both', expand=True, padx=6, pady=4)
        tree_frame = ttk.Frame(panes)
        self.view = ttk.Treeview(tree_frame, columns=('type', 'status'), selectmode='browse')
        self.view.heading('#0', text='Node')
        self.view.heading('type', text='Type')
        self.view.heading('status', text='Status')
        self.view.column('#0', width=420)
        self.view.column('type', width=230)
        self.view.column('status', width=110)
        scroll = ttk.Scrollbar(tree_frame, orient='vertical', command=self.view.yview)
        self.view.configure(yscrollcommand=scroll.set)
        self.view.pack(side='left', fill='both', expand=True)
        scroll.pack(side='right', fill='y')
        for status, colour in STATUS_COLOURS.items():
            self.view.tag_configure(status, background=colour)
        for status, colour in LAST_COLOURS.items():
            self.view.tag_configure('last_' + status, background=colour)
        panes.add(tree_frame, weight=4)

        log_frame = ttk.Frame(panes)
        self.log = tk.Listbox(log_frame, height=8, font='TkFixedFont')
        log_scroll = ttk.Scrollbar(log_frame, orient='vertical', command=self.log.yview)
        self.log.configure(yscrollcommand=log_scroll.set)
        self.log.pack(side='left', fill='both', expand=True)
        log_scroll.pack(side='right', fill='y')
        panes.add(log_frame, weight=1)

        self.nodes = {}              # uid -> node entry of the structure message
        self.status = {}             # uid -> current status
        self.last = {}               # uid -> last result before the node was reset to IDLE
        self.tree_name = ''
        self.start = None            # time of the first status change of the tree

    def label(self, node):
        if node.get('subtree'):
            return f"SubTree: {node['subtree']}"
        return node['name']

    def load(self, data):
        structure = json.loads(data)
        self.view.delete(*self.view.get_children())
        self.nodes = {n['uid']: n for n in structure['nodes']}
        self.status, self.last, self.start = {}, {}, None
        for node in structure['nodes']:
            parent = '' if node['parent'] < 0 else str(node['parent'])
            kind = node['type'] if node['type'] != node['name'] or node.get('subtree') else ''
            self.view.insert(parent, 'end', iid=str(node['uid']), text=self.label(node),
                             values=(kind or node['category'], 'IDLE'), open=node['parent'] < 0)
        self.tree_name = structure.get('tree', '')
        self.title.configure(text=f'Tree: {self.tree_name} - running')
        self.log.delete(0, 'end')

    def update(self, data):
        change = json.loads(data)
        uid, status = change['uid'], change['status']
        if uid not in self.nodes:
            return
        self.status[uid] = status
        if self.start is None:
            self.start = change['time']
        if status == 'IDLE':
            previous = change['previous']
            if previous in LAST_COLOURS:
                self.last[uid] = previous
            tags = ('last_' + self.last[uid],) if uid in self.last else ()
            shown = f'IDLE ({self.last[uid].lower()})' if uid in self.last else 'IDLE'
        else:
            tags, shown = (status,), status
            node = self.nodes[uid]
            if node['category'] == 'Action' or node.get('subtree') or status != 'RUNNING':
                self.log.insert('end', f"{change['time'] - self.start:7.1f} s  {self.label(node):<40} "
                                       f"{change['previous']} -> {status}")
                if self.log.size() > MAX_LOG:
                    self.log.delete(0)
                self.log.see('end')
        self.view.item(str(uid), tags=tags, values=(self.view.item(str(uid), 'values')[0], shown))
        if uid == self.root() and status in ('SUCCESS', 'FAILURE'):
            self.title.configure(text=f'Tree: {self.tree_name} - finished with {status}')

    def root(self):
        return next((uid for uid, n in self.nodes.items() if n['parent'] < 0), None)

    def refresh_current(self):
        """Path from the root to the deepest running node, opened and shown when following."""
        running = [uid for uid, s in self.status.items() if s == 'RUNNING']
        if not running:
            return
        parents = {self.nodes[uid]['parent'] for uid in running}
        leaves = [uid for uid in running if uid not in parents]
        uid = leaves[0] if leaves else running[0]
        path = []
        node = uid
        while node is not None and node >= 0:
            path.append(node)
            node = self.nodes[node]['parent'] if node in self.nodes else None
        path.reverse()
        names = [self.label(self.nodes[n]) for n in path
                 if self.nodes[n].get('subtree') or self.nodes[n]['name'] != self.nodes[n]['type']]
        self.current.configure(text='Running: ' + '  >  '.join(names))
        if self.follow.get():
            for n in path[:-1]:
                self.view.item(str(n), open=True)
            self.view.see(str(uid))


class SelectionTab:
    """Part selection tab: parts of the bin, candidate details and the decision tree."""

    def __init__(self, parent):
        self.frame = ttk.Frame(parent)
        self.summary = ttk.Label(self.frame, text='Waiting for a part selection...',
                                 font=('TkDefaultFont', 11, 'bold'), wraplength=1000, justify='left')
        self.summary.pack(fill='x', padx=6, pady=4)
        panes = ttk.PanedWindow(self.frame, orient='horizontal')
        panes.pack(fill='both', expand=True, padx=6, pady=4)

        left = ttk.Frame(panes)
        self.parts = ttk.Treeview(left, columns=('state', 'score', 'detail'), show='headings', height=8,
                                  selectmode='browse')
        for column, title, width in (('state', 'Part', 120), ('score', 'P(success) / score', 130), ('detail', 'Decision', 260)):
            self.parts.heading(column, text=title)
            self.parts.column(column, width=width, anchor='w')
        self.parts.tag_configure('chosen', background=STATUS_COLOURS['SUCCESS'])
        self.parts.tag_configure('rejected', background=LAST_COLOURS['FAILURE'])
        self.parts.pack(fill='x')
        self.parts.bind('<<TreeviewSelect>>', lambda _: self.show_part())
        self.details = tk.Text(left, width=50, height=24, font='TkFixedFont', state='disabled')
        self.details.pack(fill='both', expand=True, pady=(6, 0))
        panes.add(left, weight=1)

        right = ttk.Frame(panes)
        self.canvas = tk.Canvas(right, background='white')
        xscroll = ttk.Scrollbar(right, orient='horizontal', command=self.canvas.xview)
        yscroll = ttk.Scrollbar(right, orient='vertical', command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=xscroll.set, yscrollcommand=yscroll.set)
        yscroll.pack(side='right', fill='y')
        xscroll.pack(side='bottom', fill='x')
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Configure>', lambda _: self.draw_tree())
        panes.add(right, weight=2)
        self.trace = None

    def load(self, data):
        self.trace = json.loads(data)
        t = self.trace
        stamp = time.strftime('%H:%M:%S', time.localtime(time.time()))
        chosen = t['chosen'] or 'none'
        ranking = 'decision tree' if t['tree'] and t['ranking'] == 'classifier' else (t['ranking'] or '-')
        self.summary.configure(text=f"[{stamp}] {t['bin']}: chosen {chosen}  |  candidates from {t['source']}"
                                    f"  |  ranked by {ranking}")
        self.parts.delete(*self.parts.get_children())
        ordered = sorted(t['candidates'], key=lambda c: (c['part'] != t['chosen'], -self.value(c)))
        for c in ordered:
            chosen_part = c['part'] == t['chosen']
            detail = 'chosen' if chosen_part else 'candidate, lower score'
            self.parts.insert('', 'end', iid=c['part'], values=(c['part'], f'{self.value(c):.2f}', detail),
                              tags=('chosen',) if chosen_part else ())
        for part, reasons in sorted(t['rejected'].items()):
            self.parts.insert('', 'end', iid=part, values=(part, '-', 'rejected: ' + ', '.join(reasons)),
                              tags=('rejected',))
        if t['chosen']:
            self.parts.selection_set(t['chosen'])
        self.show_part()

    @staticmethod
    def value(candidate):
        """Ranking value: probability of success from the tree, or the heuristic score."""
        p = candidate.get('probability')
        return p if p is not None else candidate['score']

    def candidate(self, part):
        return next((c for c in self.trace['candidates'] if c['part'] == part), None) if self.trace else None

    def selected_part(self):
        selection = self.parts.selection()
        return selection[0] if selection else None

    def show_part(self):
        part = self.selected_part()
        c = self.candidate(part)
        lines = []
        if c is not None:
            weights = self.trace['heuristic_weights']
            if c.get('probability') is not None:
                lines.append(f"{part}: P(success) = {c['probability']:.2f} (decision tree)")
            lines.append(f"{part}: heuristic score = {c['score']:.2f}")
            lines.append('')
            lines.append(f"{'feature':<16}{'value':>7}{'weight':>8}{'contrib':>9}")
            for name, value in c['features'].items():
                w = weights.get(name, 0.0)
                lines.append(f'{name:<16}{value:>7g}{w:>8g}{w * value + 0.0:>9.2f}')
        elif part and self.trace and part in self.trace['rejected']:
            lines.append(f'{part} is not a candidate:')
            lines += [f'  - {reason}' for reason in self.trace['rejected'][part]]
        self.details.configure(state='normal')
        self.details.delete('1.0', 'end')
        self.details.insert('end', '\n'.join(lines))
        self.details.configure(state='disabled')
        self.draw_tree()

    def draw_tree(self):
        canvas = self.canvas
        canvas.delete('all')
        if self.trace is None:
            return
        tree = self.trace.get('tree')
        if not tree:
            canvas.create_text(20, 20, anchor='nw', width=max(200, canvas.winfo_width() - 40),
                               font=('TkDefaultFont', 11),
                               text='No trained decision tree yet.\n\nThe rules choose the candidates and they are '
                                    'ranked by the heuristic score shown on the left (sum of weight x feature).\n'
                                    'Train the tree with: ros2 run bin_picking_reasoning train_part_selector')
            return
        nodes = {n['id']: n for n in tree['nodes']}
        c = self.candidate(self.selected_part())
        path = set(c.get('path', [])) if c else set()

        # Leaves are spread evenly; an inner node sits above the middle of its leaves.
        positions, next_leaf = {}, [0]

        def place(node_id, depth):
            n = nodes[node_id]
            if n['feature'] is None:
                positions[node_id] = (next_leaf[0], depth)
                next_leaf[0] += 1
            else:
                place(n['left'], depth + 1)
                place(n['right'], depth + 1)
                positions[node_id] = ((positions[n['left']][0] + positions[n['right']][0]) / 2, depth)

        place(0, 0)
        box_w, box_h, gap_x, gap_y = 150, 46, 14, 70
        width = max(canvas.winfo_width(), next_leaf[0] * (box_w + gap_x) + 40)

        def xy(node_id):
            column, depth = positions[node_id]
            return 20 + box_w / 2 + column * (box_w + gap_x), 30 + depth * (box_h + gap_y)

        for node_id, n in nodes.items():
            if n['feature'] is None:
                continue
            x, y = xy(node_id)
            for child, text in ((n['left'], 'yes'), (n['right'], 'no')):
                cx, cy = xy(child)
                on_path = node_id in path and child in path
                canvas.create_line(x, y + box_h / 2, cx, cy - box_h / 2, width=4 if on_path else 1,
                                   fill=PATH_COLOUR if on_path else '#888888')
                canvas.create_text((x + cx) / 2, (y + cy) / 2, text=text, fill='#555555')
        for node_id, n in nodes.items():
            x, y = xy(node_id)
            on_path = node_id in path
            if n['feature'] is None:
                fill = '#cdeccd' if n['success'] >= 0.5 else '#f6d0d0'
                text = f"P(success) = {n['success']:.2f}\n{n['samples']} samples"
            else:
                fill = '#e8eefc'
                value = f"  [{c['features'][n['feature']]:g}]" if c and on_path else ''
                text = f"{n['feature']} <= {n['threshold']:.2f}{value}\n{n['samples']} samples"
            canvas.create_rectangle(x - box_w / 2, y - box_h / 2, x + box_w / 2, y + box_h / 2, fill=fill,
                                    outline=PATH_COLOUR if on_path else '#666666', width=3 if on_path else 1)
            canvas.create_text(x, y, text=text, font=('TkDefaultFont', 8), justify='center')
        depth = max(d for _, d in positions.values())
        canvas.configure(scrollregion=(0, 0, width, 60 + (depth + 1) * (box_h + gap_y)))


class Viewer:

    def __init__(self, inbox):
        self.inbox = inbox
        self.root = tk.Tk()
        self.root.title('Bin picking monitor')
        self.root.geometry('1100x750')
        notebook = ttk.Notebook(self.root)
        notebook.pack(fill='both', expand=True)
        self.tree_tab = TreeTab(notebook)
        self.selection_tab = SelectionTab(notebook)
        notebook.add(self.tree_tab.frame, text='Behaviour tree')
        notebook.add(self.selection_tab.frame, text='Part selection')
        self.root.after(100, self.poll)

    def poll(self):
        handlers = {'structure': self.tree_tab.load, 'status': self.tree_tab.update,
                    'selection': self.selection_tab.load}
        try:
            while True:
                kind, data = self.inbox.get_nowait()
                handlers[kind](data)
        except queue.Empty:
            pass
        self.tree_tab.refresh_current()
        self.root.after(150, self.poll)


def main(args=None):
    rclpy.init(args=args)
    inbox = queue.Queue()
    node = Listener(inbox)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        Viewer(inbox).root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
