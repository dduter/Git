"""순찰 JSONL과 통합 이벤트를 동일한 판정기에 전달하는 파일 어댑터."""
import argparse
from contextlib import closing
import json
from pathlib import Path
import sys

from .catalog import load_catalog
from .engine import connect, record, start_run, timestamp


def _iter_jsonl(path, default_prefix):
    with path.open(encoding="utf-8") as stream:
        for line_no, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                event = json.loads(line)
                event_id = event.get("event_id", f"{default_prefix}/{line_no}")
                if not isinstance(event_id, str) or not event_id:
                    raise ValueError("event_id는 비어 있지 않은 문자열이어야 합니다")
                yield line_no, event_id, event
            except (ValueError, KeyError, TypeError, AttributeError) as exc:
                raise ValueError(f"{path}:{line_no}: {exc}") from exc


def replay(path, db, run, catalog, route=(), max_age=3600, moves_path=None):
    start_run(db, run, catalog, route, max_age)
    moves = []
    if moves_path is not None:
        for idx, (line_no, event_id, event) in enumerate(_iter_jsonl(moves_path, "move")):
            try:
                if event.get("type") != "move":
                    raise ValueError("이동 이벤트 파일에는 type='move' 만 허용됩니다")
                t = timestamp(event.get("timestamp"))
                if t is None:
                    raise ValueError("이동 이벤트에 timestamp가 필요합니다")
                moves.append((t, idx, line_no, event_id, event))
            except (ValueError, KeyError, TypeError, AttributeError) as exc:
                raise ValueError(f"{moves_path}:{line_no}: {exc}") from exc
        moves.sort(key=lambda item: (item[0], item[1]))
    move_idx = 0
    for line_no, event_id, event in _iter_jsonl(path, "line"):
        try:
            insp_t = timestamp(event.get("timestamp")) if event.get("type", "inspection") == "inspection" else None
            while move_idx < len(moves) and (insp_t is None or moves[move_idx][0] <= insp_t):
                _, _, m_line, move_id, move_event = moves[move_idx]
                try:
                    record(db, run, move_id, move_event, catalog, route, max_age)
                except (ValueError, KeyError, TypeError, AttributeError) as exc:
                    raise ValueError(f"{moves_path}:{m_line}: {exc}") from exc
                move_idx += 1
            yield from record(db, run, event_id, event, catalog, route, max_age)
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            if str(exc).startswith(f"{moves_path}:"):
                raise
            raise ValueError(f"{path}:{line_no}: {exc}") from exc
    while move_idx < len(moves):
        _, _, m_line, move_id, move_event = moves[move_idx]
        try:
            record(db, run, move_id, move_event, catalog, route, max_age)
        except (ValueError, KeyError, TypeError, AttributeError) as exc:
            raise ValueError(f"{moves_path}:{m_line}: {exc}") from exc
        move_idx += 1


def main(argv=None):
    parser = argparse.ArgumentParser(description="Nova Carter 팔레트 점검 이력 재생")
    for name in ("input", "db"):
        parser.add_argument("--" + name, type=Path, required=True)
    parser.add_argument("--moves", type=Path, help="별도 지게차·이동 이력 JSONL 파일")
    parser.add_argument("--zones", type=Path)
    parser.add_argument("--specs", type=Path)
    parser.add_argument("--run", required=True, help="회차와 입력 스트림을 식별하는 고유 ID")
    parser.add_argument("--route", nargs="*", default=[], help="실제 예정 촬영 면 방문 순서")
    parser.add_argument("--move-max-age", type=float, default=3600, help="이동 이력 유효 시간(초)")
    parser.add_argument("--visibility", type=Path, help="촬영 면별 추가 관측 가능 드럼 ID 목록(JSON)")
    args = parser.parse_args(argv)
    try:
        if bool(args.zones) != bool(args.specs) or (args.visibility and not args.zones):
            parser.error("--zones와 --specs는 함께 지정하며 --visibility에도 두 설정이 필요합니다")
        catalog = load_catalog(args.zones, args.specs, args.visibility) if args.zones else {"views": {}, "snapshot_only": True}
        with closing(connect(args.db)) as db:
            for result in replay(args.input, db, args.run, catalog, args.route, args.move_max_age, args.moves):
                print(json.dumps(result, ensure_ascii=False))
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    sys.exit(main())
