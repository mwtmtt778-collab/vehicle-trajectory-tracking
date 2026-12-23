"""从有序米制边界生成场地文件，支持图形编辑和无窗口导出。"""

import argparse
import sys
from pathlib import Path

import yaml

from .site_design import export, open_design


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--site', type=Path, default=Path('maps/site_01'), help='场地目录')
    parser.add_argument('--input', type=Path, help='原始边界 CSV，默认打开场地内的记录')
    parser.add_argument('--margin', type=float, help='最小边界余量，单位 m，新场地默认 2')
    parser.add_argument('--export', action='store_true', help='直接导出，不开窗口')
    args = parser.parse_args()
    if not args.export:
        from PyQt5.QtWidgets import QApplication, QFileDialog

        from .editor_window import Editor

        app = QApplication(sys.argv[:1])
        if not args.input and not (args.site / 'raw/boundary.csv').exists():
            filename, _ = QFileDialog.getOpenFileName(None, '选择边界记录', '', 'CSV (*.csv)')
            if not filename:
                return
            args.input = Path(filename)
    try:
        design = open_design(args.input, args.site, args.margin)
        if args.export:
            export(args.site, *design)
            print(f'三条单圈轨迹已保存到 {args.site.resolve()}')
            return
    except (ValueError, KeyError, OSError, TypeError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    window = Editor(args.site, *design)
    window.show()
    return app.exec_()
