#!/usr/bin/env python3
"""
Codec for the Sentry Navigation UART (AA 06) and RoboMaster 2027 V1.0.0 Referee downlink.

- Navigation RX (Decision/Nav -> Gimbal MCU): 9 bytes
    [0xAA, 0x06, vx_i16_le, vy_i16_le, wz_i16_le, xor_checksum]
  Values are int16 scaled by 1000 (m/s and rad/s).

- Referee TX (Chassis MCU -> Interboard -> Gimbal MCU -> Decision/Nav):
  Standard RoboMaster 2027 V1.0.0 frame:
    [0xA5, data_len_u16_le, seq_u8, crc8, cmd_id_u16_le, payload..., crc16_u16_le]
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
import time
from typing import Any

NAV_HEADER = 0xAA
NAV_PAYLOAD_LEN = 0x06
NAV_FRAME_LEN = 9

REF_SOF = 0xA5
REF_HEADER_LEN = 5
REF_MAX_FRAME_LEN = 256

GAME_TYPES = {
    1: "RMUC",
    2: "单项赛",
    3: "ICRA",
    4: "RMUL3V3",
    5: "RMUL步兵",
}

GAME_PROGRESS = {
    0: "未开始",
    1: "准备",
    2: "15s自检",
    3: "5s倒计时",
    4: "比赛中",
    5: "结算",
}

POSTURE_NAMES = {
    1: "进攻",
    2: "防御",
    3: "移动",
}

WARNING_LEVELS = {
    1: "双方黄牌",
    2: "黄牌",
    3: "红牌",
    4: "判负",
}

DAMAGE_REASONS = {
    0: "弹丸",
    1: "装甲离线",
    2: "超电离线",
    5: "撞击",
}

BULLET_TYPES = {
    1: "17mm",
    2: "42mm",
}


def crc8(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8C if crc & 1 else 0)
    return crc


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return crc


def _clamp_i16_mm(value: float) -> int:
    scaled = int(round(float(value) * 1000.0))
    return max(-32768, min(32767, scaled))


def encode_nav_velocity(vx_m_s: float, vy_m_s: float, wz_rad_s: float) -> bytes:
    """Encode a 9-byte AA 06 navigation velocity command frame."""
    body = struct.pack(
        "<BBhhh",
        NAV_HEADER,
        NAV_PAYLOAD_LEN,
        _clamp_i16_mm(vx_m_s),
        _clamp_i16_mm(vy_m_s),
        _clamp_i16_mm(wz_rad_s),
    )
    checksum = 0
    for b in body:
        checksum ^= b
    return body + bytes((checksum,))


def decode_nav_velocity(frame: bytes) -> tuple[float, float, float]:
    """Validate and decode a 9-byte AA 06 navigation velocity command frame."""
    if len(frame) != NAV_FRAME_LEN:
        raise ValueError(f"导航帧长度错误: {len(frame)} != {NAV_FRAME_LEN}")
    if frame[0] != NAV_HEADER or frame[1] != NAV_PAYLOAD_LEN:
        raise ValueError(f"导航帧头错误: {frame[0]:02X} {frame[1]:02X}")
    checksum = 0
    for b in frame[:-1]:
        checksum ^= b
    if checksum != frame[-1]:
        raise ValueError(f"导航帧校验错误: got 0x{frame[-1]:02X}, expect 0x{checksum:02X}")
    vx_i, vy_i, wz_i = struct.unpack_from("<hhh", frame, 2)
    return vx_i * 0.001, vy_i * 0.001, wz_i * 0.001


@dataclass(frozen=True)
class DecodedRefereeFrame:
    timestamp: float
    cmd_id: int
    name: str
    seq: int
    payload: bytes
    frame: bytes
    fields: dict[str, Any]
    summary: str


def _bits(val: int, shift: int, width: int) -> int:
    return (val >> shift) & ((1 << width) - 1)


def decode_referee_payload(cmd_id: int, payload: bytes) -> tuple[str, dict[str, Any], str]:
    """Decode any of the 16 RoboMaster 2027 V1.0.0 referee commands without raising."""
    n = len(payload)
    try:
        if cmd_id == 0x0001 and n == 11:
            gt_prog, remain, sync_ts = struct.unpack("<BHQ", payload)
            gt = gt_prog & 0x0F
            prog = (gt_prog >> 4) & 0x0F
            fields = {
                "game_type": gt,
                "game_progress": prog,
                "stage_remain_time": remain,
                "sync_timestamp": sync_ts,
            }
            summary = f"{GAME_TYPES.get(gt, gt)} {GAME_PROGRESS.get(prog, prog)} remain={remain}s"
            return "比赛状态", fields, summary

        if cmd_id == 0x0002 and n == 1:
            (winner,) = struct.unpack("<B", payload)
            names = {0: "平局", 1: "红方胜", 2: "蓝方胜"}
            return "比赛结果", {"winner": winner}, f"winner={names.get(winner, winner)}"

        if cmd_id == 0x0003 and n == 24:
            (
                a1, a3, a4, dmg_diff, a7, out_r, a_base, out_b, e_base, a_ctrl, e_ctrl
            ) = struct.unpack("<H2xHHhHHHHHHH", payload)
            fields = {
                "ally_1_robot_hp": a1,
                "ally_3_robot_hp": a3,
                "ally_4_robot_hp": a4,
                "damage_difference": dmg_diff,
                "ally_7_robot_hp": a7,
                "outpost_r_hp": out_r,
                "ally_base_hp": a_base,
                "outpost_b_hp": out_b,
                "enemy_base_hp": e_base,
                "ally_control_degree": a_ctrl,
                "enemy_control_degree": e_ctrl,
            }
            summary = f"哨兵HP={a7} 基地={a_base}/{e_base} R/B前哨={out_r}/{out_b} 伤差={dmg_diff}"
            return "血量与伤害差", fields, summary

        if cmd_id == 0x0101 and n == 8:
            e1, e2 = struct.unpack("<II", payload)
            fields = {
                "event_data_1": e1,
                "event_data_2": e2,
                "supply_zone": _bits(e1, 0, 1),
                "small_energy": _bits(e1, 1, 2),
                "big_energy": _bits(e1, 3, 2),
                "high_point": _bits(e1, 17, 1),
                "last_dart_hit_time": _bits(e2, 4, 9),
                "last_dart_hit_target": _bits(e2, 13, 3),
                "rmul_center_control": _bits(e2, 26, 2),
            }
            summary = f"补给={fields['supply_zone']} e1=0x{e1:08X} e2=0x{e2:08X}"
            return "场地事件与控制", fields, summary

        if cmd_id == 0x0104 and n == 3:
            level, offend_id, count = struct.unpack("<BBB", payload)
            fields = {"level": level, "offending_robot_id": offend_id, "count": count}
            summary = f"{WARNING_LEVELS.get(level, level)} robot={offend_id} count={count}"
            return "裁判警告", fields, summary

        if cmd_id == 0x0201 and n == 17:
            (
                rid, level, cur_hp, max_hp, cool, heat_lim, pwr_lim, spd_lim, out
            ) = struct.unpack("<BBHHHHHfB", payload)
            pg = (out >> 0) & 1
            pc = (out >> 1) & 1
            ps = (out >> 2) & 1
            fields = {
                "robot_id": rid,
                "robot_level": level,
                "current_hp": cur_hp,
                "maximum_hp": max_hp,
                "shooter_barrel_cooling_value": cool,
                "shooter_barrel_heat_limit": heat_lim,
                "chassis_power_limit": pwr_lim,
                "bullet_speed_limit": spd_lim,
                "power_gimbal": pg,
                "power_chassis": pc,
                "power_shooter": ps,
            }
            summary = (
                f"ID={rid} Lv{level} HP={cur_hp}/{max_hp} P_lim={pwr_lim}W "
                f"V_lim={spd_lim:.1f}m/s 24V(G/C/S)={pg}/{pc}/{ps}"
            )
            return "机器人性能与电源", fields, summary

        if cmd_id == 0x0202 and n == 14:
            _, _, _, buf_e, heat17, heat42 = struct.unpack("<HHfHHH", payload)
            fields = {
                "buffer_energy": buf_e,
                "shooter_17mm_barrel_heat": heat17,
                "shooter_42mm_barrel_heat": heat42,
            }
            summary = f"缓冲={buf_e}J 17mm热量={heat17} 42mm热量={heat42}"
            return "缓冲能量与热量", fields, summary

        if cmd_id == 0x0203 and n == 12:
            x, y, angle = struct.unpack("<fff", payload)
            fields = {"x": x, "y": y, "angle": angle}
            summary = f"x={x:.2f} y={y:.2f} ang={angle:.1f}°"
            return "本机位置与朝向", fields, summary

        if cmd_id == 0x0204 and n == 7:
            rec, cool, dfn, vuln, atk = struct.unpack("<BHBBH", payload)
            fields = {
                "recovery_buff": rec,
                "cooling_buff": cool,
                "defence_buff": dfn,
                "vulnerability_buff": vuln,
                "attack_buff": atk,
            }
            summary = f"回血={rec}% 冷却+{cool} 防御={dfn}% 易伤={vuln}% 攻击={atk}%"
            return "机器人增益", fields, summary

        if cmd_id == 0x0206 and n == 7:
            armor_reason, hit_seq, hit_x, hit_y = struct.unpack("<BHhh", payload)
            armor_id = armor_reason & 0x0F
            reason = (armor_reason >> 4) & 0x0F
            fields = {
                "armor_id": armor_id,
                "hp_deduction_reason": reason,
                "hit_sequence": hit_seq,
                "hit_position_x": hit_x,
                "hit_position_y": hit_y,
            }
            summary = f"armor={armor_id} {DAMAGE_REASONS.get(reason, reason)} seq={hit_seq} ({hit_x},{hit_y})mm"
            return "伤害事件", fields, summary

        if cmd_id == 0x0207 and n == 7:
            btype, snum, freq, speed = struct.unpack("<BBBf", payload)
            fields = {
                "bullet_type": btype,
                "shooter_number": snum,
                "launching_frequency": freq,
                "initial_speed": speed,
            }
            summary = f"{BULLET_TYPES.get(btype, btype)} shooter={snum} {freq}Hz {speed:.2f}m/s"
            return "射击事件", fields, summary

        if cmd_id == 0x0208 and n == 8:
            p17, p42, gold, fort = struct.unpack("<HHHH", payload)
            fields = {
                "projectile_allowance_17mm": p17,
                "projectile_allowance_42mm": p42,
                "remaining_gold_coin": gold,
                "projectile_allowance_fortress": fort,
            }
            summary = f"17mm余弹={p17} 42mm={p42} 金币={gold} 堡垒={fort}"
            return "发弹量与金币", fields, summary

        if cmd_id == 0x0209 and n == 6:
            r1, r2 = struct.unpack("<IH", payload)
            fields = {"rfid_status": r1, "rfid_status_2": r2, "supply_zone": r1 & 1}
            summary = f"rfid1=0x{r1:08X} rfid2=0x{r2:04X} (补给bit0={r1 & 1})"
            return "RFID 区域状态", fields, summary

        if cmd_id == 0x020B and n == 40:
            hx, hy, s3x, s3y, s4x, s4y = struct.unpack("<2f8x4f8x", payload)
            fields = {
                "heavyengineer_x": hx,
                "heavyengineer_y": hy,
                "standard_3_x": s3x,
                "standard_3_y": s3y,
                "standard_4_x": s4x,
                "standard_4_y": s4y,
            }
            summary = f"重装=({hx:.1f},{hy:.1f}) 步3=({s3x:.1f},{s3y:.1f}) 步4=({s4x:.1f},{s4y:.1f})"
            return "己方地面机器人位置", fields, summary

        if cmd_id == 0x020D and n == 14:
            info1, info2, info3 = struct.unpack("<IHQ", payload)
            posture = _bits(info2, 12, 2)
            enhanced = _bits(info2, 15, 1)
            out_of_combat = _bits(info2, 0, 1)
            team_rem = _bits(info2, 1, 11)
            fields = {
                "projectile_exchanged": _bits(info1, 0, 11),
                "remote_projectile_exchange_count": _bits(info1, 11, 4),
                "remote_hp_exchange_count": _bits(info1, 15, 4),
                "free_revive_available": _bits(info1, 19, 1),
                "instant_revive_available": _bits(info1, 20, 1),
                "instant_revive_cost": _bits(info1, 21, 10),
                "out_of_combat": out_of_combat,
                "team_projectile_remaining": team_rem,
                "posture": posture,
                "energy_available": _bits(info2, 14, 1),
                "enhanced": enhanced,
                "attack_time": _bits(info3, 0, 8),
                "defence_time": _bits(info3, 8, 8),
                "movement_time": _bits(info3, 16, 8),
                "enhanced_attack_time": _bits(info3, 32, 8),
                "enhanced_defence_time": _bits(info3, 40, 8),
                "enhanced_movement_time": _bits(info3, 48, 8),
            }
            enh_tag = "+强化" if enhanced else ""
            summary = f"姿态={POSTURE_NAMES.get(posture, posture)}{enh_tag} 脱战={out_of_combat} 余兑={team_rem}"
            return "哨兵状态与姿态", fields, summary

        if cmd_id == 0x0303 and n == 12:
            tx, ty, kb, tid, src = struct.unpack("<ffBBH", payload)
            fields = {
                "target_position_x": tx,
                "target_position_y": ty,
                "cmd_keyboard": kb,
                "target_robot_id": tid,
                "cmd_source": src,
            }
            if tid:
                summary = f"目标机器人ID={tid} kb=0x{kb:02X} src={src}"
            else:
                summary = f"坐标=({tx:.2f},{ty:.2f}) kb=0x{kb:02X} src={src}"
            return "小地图目标指令", fields, summary
    except struct.error:
        pass

    return f"未知/异常(len={n})", {}, f"len={n} hex={payload.hex(' ').upper()}"


class RefereeStreamDecoder:
    """Streaming decoder for RoboMaster 2027 V1.0.0 referee frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.valid_frames = 0
        self.crc8_errors = 0
        self.crc16_errors = 0
        self.length_errors = 0

    def feed(self, data: bytes, timestamp: float | None = None) -> tuple[list[DecodedRefereeFrame], bytes]:
        """Feed raw bytes and return (decoded_frames, skipped_raw_bytes)."""
        if timestamp is None:
            timestamp = time.monotonic()
        self._buf.extend(data)
        frames: list[DecodedRefereeFrame] = []
        skipped = bytearray()

        while self._buf:
            if self._buf[0] != REF_SOF:
                skipped.append(self._buf.pop(0))
                continue
            if len(self._buf) < REF_HEADER_LEN:
                break
            if crc8(bytes(self._buf[:4])) != self._buf[4]:
                self.crc8_errors += 1
                skipped.append(self._buf.pop(0))
                continue
            data_len = struct.unpack_from("<H", self._buf, 1)[0]
            total_len = data_len + 9
            if total_len > REF_MAX_FRAME_LEN:
                self.length_errors += 1
                skipped.append(self._buf.pop(0))
                continue
            if len(self._buf) < total_len:
                break
            raw_frame = bytes(self._buf[:total_len])
            expected_crc16 = struct.unpack_from("<H", raw_frame, total_len - 2)[0]
            if crc16(raw_frame[:-2]) != expected_crc16:
                self.crc16_errors += 1
                skipped.append(self._buf.pop(0))
                continue
            del self._buf[:total_len]
            seq = raw_frame[3]
            cmd_id = struct.unpack_from("<H", raw_frame, 5)[0]
            payload = raw_frame[7:-2]
            name, fields, summary = decode_referee_payload(cmd_id, payload)
            self.valid_frames += 1
            frames.append(
                DecodedRefereeFrame(
                    timestamp=timestamp,
                    cmd_id=cmd_id,
                    name=name,
                    seq=seq,
                    payload=payload,
                    frame=raw_frame,
                    fields=fields,
                    summary=summary,
                )
            )

        return frames, bytes(skipped)
