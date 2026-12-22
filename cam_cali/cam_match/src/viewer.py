"""A fixed reference and the live rectified image, with no image mirroring."""
import tkinter as tk

import cv2
from PIL import Image, ImageOps, ImageTk


class Viewer:
    def __init__(self, reference, metadata, settings):
        self.root = tk.Tk()
        self.root.title('Camera Match - Reference demo / Live external camera')
        self.root.geometry('1400x650')
        self.root.configure(bg='#171c24')
        self.closed = False
        self.reference = Image.fromarray(cv2.cvtColor(reference, cv2.COLOR_BGR2RGB))
        self.reference_size = None
        self.photos = [None, None]
        self.error = None
        self.status = tk.StringVar(value='Preparing to move Franka to HOME. Keep the path clear.')
        top = tk.Frame(self.root)
        top.pack(fill='x')
        tk.Label(top, textvariable=self.status, anchor='w').pack(side='left', fill='x', expand=True)
        tk.Button(top, text='Exit (Q)', command=self.close).pack(side='right')
        panels = tk.Frame(self.root, bg='#171c24')
        panels.pack(fill='both', expand=True)
        panels.columnconfigure((0, 1), weight=1, uniform='camera')
        panels.rowconfigure(1, weight=1)
        titles = [f'Reference demo - ep{metadata["episode"]} / frame {metadata["frame"]} (still)',
                  'External camera (live)']
        self.labels = []
        for column, title in enumerate(titles):
            tk.Label(panels, text=title, fg='white', bg='#171c24', font=('', 16)).grid(row=0, column=column, pady=10)
            label = tk.Label(panels, bg='#10141b')
            label.grid(row=1, column=column, sticky='nsew', padx=6, pady=6)
            self.labels.append(label)
        tk.Label(self.root, text=metadata['root'], anchor='w', fg='#b8c5d6', bg='#171c24').pack(fill='x')
        self.root.attributes('-fullscreen', settings['fullscreen'])
        self.root.bind('<F11>', lambda _: self.root.attributes('-fullscreen', not self.root.attributes('-fullscreen')))
        self.root.bind('<Escape>', lambda _: self.root.attributes('-fullscreen', False))
        self.root.bind('<q>', lambda _: self.close())
        self.root.bind('<Q>', lambda _: self.close())
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.root.update()

    def close(self):
        if not self.closed:
            self.closed = True
            self.root.destroy()

    def render(self, column, image):
        label = self.labels[column]
        size = (max(1, label.winfo_width()), max(1, label.winfo_height()))
        scaled = ImageOps.contain(image, size)
        self.photos[column] = ImageTk.PhotoImage(scaled)
        label.configure(image=self.photos[column])
        return size

    def run(self, read_frame, hz):
        self.status.set('At HOME. Adjust the external camera to match the reference. F11: Fullscreen / Q: Exit')

        def update():
            if self.closed:
                return
            try:
                image = read_frame()
                size = (self.labels[0].winfo_width(), self.labels[0].winfo_height())
                if size != self.reference_size:
                    self.reference_size = self.render(0, self.reference)
                self.render(1, Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB)))
                self.root.after(max(1, round(1000 / hz)), update)
            except Exception as exc:
                self.error = exc
                self.close()

        self.root.after(0, update)
        self.root.mainloop()
        if self.error is not None:
            raise self.error
