"""
스크립트의 명령어 옵션(argparse)을 읽어서 GUI 입력칸 목록으로 바꾸기

  각 스크립트(slam2d.py, tilt3d.py)는 build_parser()를 내보낸다.
  GUI는 그 옵션 목록을 보고 칸을 자동으로 만든다.
  → 스크립트에 새 옵션이 생겨도 GUI를 고치지 않아도 "고급 옵션"에 칸이 생긴다.

옵션 종류 (kind)
  positional : 위치 인자 (예: 녹화 파일)
  flag       : store_true  → 체크하면 옵션을 붙임 (예: --edge-filter)
  flag_off   : store_false → 체크하면 옵션을 붙임 (예: --no-clean)
  choice     : choices가 있음 → 드롭다운
  pair       : nargs=2 → 숫자 두 개 (예: --blind 150 210)
  value      : 값 하나 (숫자 또는 글)

  python laptop/gui_options.py laptop/slam2d.py    # 읽은 옵션 목록 출력 (확인용)
"""
import argparse
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load_parser(script_path):
    """스크립트 파일을 불러와 build_parser()가 만든 파서를 돌려준다."""
    os.environ.setdefault("MPLBACKEND", "Agg")  # 그림 창 기능은 GUI에서 안 씀
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    name = "_gui_" + os.path.splitext(os.path.basename(script_path))[0]
    spec = importlib.util.spec_from_file_location(name, script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.build_parser()


def option_list(parser):
    """파서 → 옵션 정보(dict) 목록. --help는 뺀다."""
    out = []
    for act in parser._actions:  # argparse에 공개 목록이 없어서 내부 목록을 읽음
        if isinstance(act, argparse._HelpAction):
            continue
        longs = [s for s in act.option_strings if s.startswith("--")]
        flag = longs[0] if longs else (act.option_strings[0] if act.option_strings else None)
        if not act.option_strings:
            kind = "positional"
        elif isinstance(act, argparse._StoreTrueAction):
            kind = "flag"
        elif isinstance(act, argparse._StoreFalseAction):
            kind = "flag_off"
        elif act.choices:
            kind = "choice"
        elif act.nargs == 2:
            kind = "pair"
        else:
            kind = "value"
        out.append({
            "dest": act.dest,
            "flag": flag,
            "kind": kind,
            "default": act.default,
            "help": act.help or "",
            "choices": list(act.choices) if act.choices else None,
            "nargs": act.nargs,
            "type": "float" if act.type is float else ("int" if act.type is int else "str"),
            "required": bool(act.required) or kind == "positional",
            "metavar": act.metavar,
        })
    return out


def script_options(script_path):
    return option_list(load_parser(script_path))


if __name__ == "__main__":
    for path in sys.argv[1:] or [os.path.join(HERE, "slam2d.py"), os.path.join(HERE, "tilt3d.py")]:
        print(f"[{os.path.basename(path)}]")
        for o in script_options(path):
            print(f"  {o['kind']:10s} {o['flag'] or o['dest']:16s} 기본값={o['default']!r:8s} {o['help']}")
