"""ARM #1 팔레트 자리 장부 (rclpy 없이). isaacsim/scene/conveyor_diverter/palletizer.py 의 PalletBook 을 옮긴 것입니다."""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence


class PalletBook:
    """팔레트별 자리 장부. order[등급] = 채우는 순서 (로봇에서 먼 자리부터)."""

    def __init__(self, order: Dict[str, Sequence[int]], slots: int = 4):
        self.slots = int(slots)
        for grade, seq in order.items():
            if sorted(seq) != list(range(self.slots)):
                raise ValueError(f"{grade} 팔레트의 자리 순서가 0..{self.slots - 1} 이 아닙니다: {list(seq)}")
        self.order = {grade: tuple(int(i) for i in seq) for grade, seq in order.items()}
        self.placed: Dict[str, Dict[int, int]] = {grade: {} for grade in self.order}
        self.reserved: Dict[str, Dict[int, int]] = {grade: {} for grade in self.order}
        self.exchanges = {grade: 0 for grade in self.order}

    def next_slot(self, grade: str) -> Optional[int]:
        taken = set(self.placed[grade]) | set(self.reserved[grade])
        return next((slot for slot in self.order[grade] if slot not in taken), None)

    def reserve(self, grade: str, slot: int, index: int) -> None:
        if slot in self.placed[grade] or slot in self.reserved[grade]:
            raise ValueError(f"{grade} 팔레트의 자리 {slot} 은 이미 찼습니다")
        self.reserved[grade][slot] = int(index)

    def release(self, grade: str, slot: int) -> None:
        self.reserved[grade].pop(slot, None)

    def place(self, grade: str, slot: int, index: int) -> None:
        self.reserved[grade].pop(slot, None)
        if slot in self.placed[grade]:
            raise ValueError(f"{grade} 팔레트의 자리 {slot} 에는 이미 드럼 #{self.placed[grade][slot]} 이 있습니다")
        self.placed[grade][slot] = int(index)

    def full(self, grade: str) -> bool:
        return len(self.placed[grade]) >= self.slots

    def clear(self, grade: str) -> List[int]:
        gone = sorted(self.placed[grade].values())
        self.placed[grade] = {}
        self.exchanges[grade] += 1
        return gone
