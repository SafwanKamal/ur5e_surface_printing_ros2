"""Shared look, fonts, wheel scrolling and inline field validation for the console."""
import math
import tkinter as tk
from tkinter import font as tkfont
from tkinter import ttk

PALETTE = {
    'bg': '#ffffff', 'card': '#ffffff', 'border': '#cbd5e1', 'text': '#0f172a', 'muted': '#475569',
    'header': '#10283f', 'header_chip': '#1f3b57', 'header_text': '#9de0d9',
    'accent': '#0f766e', 'accent_hover': '#115e59', 'danger': '#b91c1c', 'danger_hover': '#991b1b',
    'warn': '#b45309', 'ok': '#15803d', 'mock': '#0f766e', 'physical': '#c2410c',
    'invalid_bg': '#fee2e2', 'step_todo': '#e2e8f0', 'step_done': '#ccfbf1', 'step_bad': '#fee2e2',
    'log_bg': '#0c1726', 'log_fg': '#d5e3ee', 'log_error': '#fca5a5', 'log_warn': '#fcd34d',
    'log_gui': '#7dd3fc', 'log_cmd': '#94a3b8', 'log_ok': '#86efac',
}
_FAMILY = None
_MONO = None
_SCROLLABLE = set()


def _pick(root, candidates, fallback):
    try:
        available = set(tkfont.families(root))
    except tk.TclError:
        return fallback
    return next((name for name in candidates if name in available), fallback)


def font(size, weight='normal'):
    return (_FAMILY or 'TkDefaultFont', size, weight)


def mono(size, weight='normal'):
    return (_MONO or 'TkFixedFont', size, weight)


def fit_window(root, width, height):
    """Default size that fits small laptop screens (e.g. 1366x768)."""
    try:
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    except tk.TclError:
        return width, height
    return max(640, min(width, sw - 40)), max(480, min(height, sh - 90))


def apply(root):
    global _FAMILY, _MONO
    _FAMILY = _pick(root, ('Ubuntu', 'DejaVu Sans', 'Noto Sans', 'Liberation Sans', 'Helvetica'), 'TkDefaultFont')
    _MONO = _pick(root, ('Ubuntu Mono', 'DejaVu Sans Mono', 'Noto Sans Mono', 'Liberation Mono'), 'TkFixedFont')
    p = PALETTE
    root.configure(bg=p['bg'])
    style = ttk.Style(root)
    style.theme_use('clam')
    style.configure('.', font=font(10), background=p['bg'], foreground=p['text'])
    style.configure('TFrame', background=p['bg'])
    style.configure('TLabel', background=p['bg'], foreground=p['text'])
    style.configure('TCheckbutton', background=p['bg'])
    style.map('TCheckbutton', background=[('active', p['bg'])])
    style.configure('TNotebook', background=p['bg'], borderwidth=1, bordercolor=p['border'], tabmargins=(0, 4, 0, 0))
    style.configure('TNotebook.Tab', padding=(16, 7), font=font(10, 'bold'), background='#dbe3ec',
                    foreground=p['muted'], borderwidth=0)
    style.map('TNotebook.Tab', background=[('selected', p['card'])], foreground=[('selected', p['text'])])
    style.configure('Card.TLabelframe', background=p['card'], bordercolor=p['border'], relief='solid', borderwidth=1)
    style.configure('Card.TLabelframe.Label', background=p['card'], foreground=p['text'], font=font(11, 'bold'))
    style.configure('TEntry', fieldbackground='white', padding=(6, 4))
    style.configure('Invalid.TEntry', fieldbackground=p['invalid_bg'], bordercolor=p['danger'], padding=(6, 4))
    style.configure('TCombobox', padding=(6, 3))
    style.configure('TButton', padding=(12, 6), background='#e2e8f0', bordercolor=p['border'])
    style.map('TButton', background=[('disabled', '#eef2f6'), ('active', '#cbd5e1')],
              foreground=[('disabled', '#94a3b8')])
    style.configure('Small.TButton', padding=(8, 3), font=font(9))
    style.configure('Primary.TButton', background=p['accent'], foreground='white', bordercolor=p['accent'],
                    font=font(10, 'bold'))
    style.map('Primary.TButton', background=[('disabled', '#a7c4c1'), ('active', p['accent_hover'])],
              foreground=[('disabled', '#eef2f6')])
    style.configure('Danger.TButton', background=p['danger'], foreground='white', bordercolor=p['danger'],
                    font=font(10, 'bold'), padding=(14, 7))
    style.map('Danger.TButton', background=[('active', p['danger_hover'])])
    style.configure('Heading.TLabel', font=font(14, 'bold'))
    style.configure('Subheading.TLabel', font=font(10, 'bold'))
    style.configure('Note.TLabel', foreground=p['muted'])
    style.configure('Info.TLabel', foreground=p['text'], font=font(10, 'bold'))
    style.configure('Warn.TLabel', foreground=p['warn'], font=font(10, 'bold'))
    style.configure('Footer.TFrame', background='#e2e8f0')
    style.configure('Footer.TLabel', background='#e2e8f0', font=font(10, 'bold'))
    style.configure('FooterError.TLabel', background='#e2e8f0', foreground=p['danger'], font=font(10, 'bold'))
    style.configure('Step.TLabel', foreground=p['muted'], font=font(11, 'bold'))
    style.configure('StepTodo.TLabel', background=p['step_todo'], foreground=p['muted'], font=font(9, 'bold'))
    style.configure('StepDone.TLabel', background=p['step_done'], foreground=p['accent'], font=font(9, 'bold'))
    style.configure('StepBad.TLabel', background=p['step_bad'], foreground=p['danger'], font=font(9, 'bold'))
    style.configure('Treeview', rowheight=24, fieldbackground='white')
    style.configure('Treeview.Heading', font=font(9, 'bold'))
    style.configure('Lock.TLabel', foreground=p['warn'], font=font(10, 'bold'))
    style.configure('Ready.TLabel', foreground=p['ok'], font=font(10, 'bold'))
    return p


def duration(seconds):
    seconds = max(0, int(math.floor(seconds)))
    hours, rest = divmod(seconds, 3600)
    minutes, secs = divmod(rest, 60)
    return f'{hours}:{minutes:02d}:{secs:02d}' if hours else f'{minutes}:{secs:02d}'


def mark_scrollable(canvas):
    _SCROLLABLE.add(str(canvas))


def enable_wheel_scrolling(root):
    """Wheel/touchpad scrolling for page canvases on X11, Windows and macOS.

    Widgets that scroll themselves (text, lists, tables) keep their own wheel.
    """
    def target(event):
        try:
            widget = root.winfo_containing(event.x_root, event.y_root)
        except (tk.TclError, KeyError):
            return None
        while widget is not None:
            if widget.winfo_class() in ('Text', 'Listbox', 'Treeview', 'TCombobox', 'Canvas') \
                    and str(widget) not in _SCROLLABLE:
                return None
            if str(widget) in _SCROLLABLE:
                return widget
            widget = widget.master
        return None

    def scroll(event):
        canvas = target(event)
        if canvas is None:
            return None
        first, last = canvas.yview()
        if first <= 0 and last >= 1:
            return 'break'
        if getattr(event, 'num', None) == 4:
            step = -1
        elif getattr(event, 'num', None) == 5:
            step = 1
        else:
            delta = event.delta
            step = -1 if delta > 0 else 1
            if abs(delta) >= 120:
                step *= max(1, abs(delta) // 120)
        canvas.yview_scroll(step * 3, 'units')
        return 'break'

    for sequence in ('<MouseWheel>', '<Button-4>', '<Button-5>'):
        root.bind_all(sequence, scroll, add='+')


def live_validate(widget, var, spec):
    """Tint an entry red while its text is not a number within its bounds."""
    low, high = spec[0], spec[1]
    whole = len(spec) > 2 and spec[2]
    optional = len(spec) > 3 and spec[3]

    def check(*_):
        try:
            if str(widget.cget('state')) == 'disabled':
                widget.configure(style='TEntry')
                return
            if optional and not var.get().strip():
                widget.configure(style='TEntry')
                return
            value = float(var.get())
            ok = (math.isfinite(value) and (low is None or value >= low) and (high is None or value <= high)
                  and (not whole or value.is_integer()))
        except (ValueError, tk.TclError):
            ok = False
        try:
            widget.configure(style='TEntry' if ok else 'Invalid.TEntry')
        except tk.TclError:
            pass
    var.trace_add('write', check)
    check()
