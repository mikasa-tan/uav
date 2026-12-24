"""Real Tk startup check; requires DISPLAY, but no ROS master or vehicle."""
import os
import threading
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from test_mission_panel import panel


@unittest.skipUnless(os.environ.get('DISPLAY'), 'requires an X display')
class PanelGuiTests(unittest.TestCase):
    def test_window_maps_with_private_named_fonts(self):
        root = panel.tk.Tk()
        # Exercise the real widget bindings with a family available on this Tk.
        # CJK selection is checked separately without requiring installed fonts.
        family = panel.tkfont.Font(root=root, name='TkDefaultFont', exists=True).actual('family')
        observed, errors = {}, []
        root.report_callback_exception = lambda *exc: errors.append(exc)
        mission = NS(z=1.2, lock=threading.RLock(), last_clock=0, data={},
                     status='GUI startup test', warning='', problem=lambda: '')
        ros = Mock()
        ros.is_shutdown.return_value = False
        ros.Time.now.return_value.to_sec.return_value = 1

        def inspect_and_close():
            try:
                observed['mapped'] = root.winfo_viewable()
                observed['title'] = root.title()
                body, heading = root._panel_fonts
                self.assertEqual(body.cget('family'), family)
                self.assertEqual(heading.cget('family'), family)
                self.assertEqual(body.cget('size'), 14)
                self.assertEqual(body.cget('weight'), 'normal')
                self.assertEqual(heading.cget('weight'), 'bold')
                style = panel.ttk.Style(root)
                self.assertEqual(str(style.lookup('TLabelframe.Label', 'font')), str(heading))
                widgets = list(root.winfo_children())
                observed['classes'] = set()
                while widgets:
                    widget = widgets.pop()
                    widgets.extend(widget.winfo_children())
                    kind = widget.winfo_class()
                    if kind in ('TLabel', 'TButton', 'TEntry'):
                        observed['classes'].add(kind)
                        font = widget.cget('font') if 'font' in widget.keys() else ''
                        if not font:
                            font = style.lookup(widget.cget('style') or kind, 'font')
                        self.assertEqual(str(font), str(body), str(widget))
            finally:
                root.destroy()

        root.after(500, inspect_and_close)
        try:
            with patch.object(panel.tk, 'Tk', return_value=root), patch.object(panel, 'rospy', ros), \
                    patch.dict(os.environ, {'EGO_PANEL_FONT': family, 'EGO_PANEL_FONT_SIZE': '14'}):
                panel.run_gui(mission)
        finally:
            try:
                root.destroy()
            except panel.tk.TclError:
                pass
        self.assertEqual(errors, [])
        self.assertTrue(observed['mapped'])
        self.assertIn('EGO', observed['title'])
        self.assertEqual(observed['classes'], {'TLabel', 'TButton', 'TEntry'})

    def test_font_selection_and_missing_font_warnings(self):
        cases = (
            ('default CJK', ('WenQuanYi Micro Hei', 'Noto Sans CJK SC'), '',
             'Noto Sans CJK SC', ()),
            ('alternative CJK', ('WenQuanYi Micro Hei',), '',
             'WenQuanYi Micro Hei', ()),
            ('explicit override', ('Noto Sans CJK SC', 'Source Han Sans SC'),
             'source han sans sc', 'Source Han Sans SC', ()),
            ('missing override', ('Noto Sans CJK SC',), 'Missing Test Font',
             'Noto Sans CJK SC', ('Requested font is unavailable',)),
            ('no CJK', (), '', None, ('No preferred CJK font found',)),
        )
        for label, families, preferred, expected, warnings in cases:
            with self.subTest(label=label):
                root = panel.tk.Tk()
                try:
                    default = panel.tkfont.Font(root=root, name='TkDefaultFont', exists=True).actual('family')
                    with patch.object(panel.tkfont, 'families', return_value=families), \
                            patch.dict(os.environ, {'EGO_PANEL_FONT': preferred, 'EGO_PANEL_FONT_SIZE': '12'}):
                        body, report, issues = panel.configure_panel_fonts(root)
                    # cget checks the requested family, not platform glyph rendering.
                    self.assertEqual(body.cget('family'), expected or default)
                    self.assertIn('requested={} 12pt'.format(expected or default), report)
                    selection_issues = [issue for issue in issues if issue.startswith(
                        ('Requested font is unavailable', 'No preferred CJK font found'))]
                    self.assertEqual(len(selection_issues), len(warnings))
                    for issue, prefix in zip(selection_issues, warnings):
                        self.assertTrue(issue.startswith(prefix), issue)
                finally:
                    root.destroy()


if __name__ == '__main__':
    unittest.main()
