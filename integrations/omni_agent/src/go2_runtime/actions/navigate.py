"""navigate_place：去一个有名字的地方（contracts/body 标准能力 motion.navigate_place）。

规划、重定位、避障在导航模块里，经 navigation/backend.py 的 `Navigator` 接进来；runner 不直接调后端，只经
navigation/worker.py 的 BackendWorker 投递请求、读快照，后端卡住也卡不住节拍。换导航栈不用改这个文件。
进 AI 档、闸门、控制权和 epoch 的检查、航向看门狗都是 VelocityRunner（motion.py）的：

  entering（进 AI 走路档）→ [locating（没定位上：先原地找位置）→] starting（设目标）
  → navigating（每拍取后端的速度经闸门发出）→ arriving（后端说到了：出零、清目标、等确认和停稳）
  → [facing（navigation.face_on_arrival：原地转到标这个地名时的朝向）→] halting（等清目标的确认）→ succeeded
  navigating 中途定位丢了：→ locating（清掉目标、原地找一轮）→ starting（设同一个目标）→ navigating，见「原地找位置」。

- 速度只经 runtime 出去：后端交来的速度走 service.drive → safety/output.py → 闸门，命令的时刻也交给闸门，
  过期的出零（S-1、S-9）。后端的控制器比节拍快的逐条直通（backend.py）：每条在后端的线程里过同一个闸门，
  这里每拍只续许可；这一拍是停、动作结束都照旧由这里出零，许可随之撤掉。
- 每个结束（到点、失败、取消、停止、租约过期、遥控抢回、超时）都先出零、关闸、投递清目标，再等后端确认目标清了、
  不在动（halting，最多 HALT_CONFIRM_S，取消的这段报 canceling）；确认了 halted 才报真。到点了却确认不了的
  按 cancel_timeout 失败：body/1 的 succeeded 必须 halted。停止另有"停运动来源 navigation"和核实（server.py）。
- 到点由后端判断；停稳后用 `distance_to()` 的闭环读数核验 place_reached（目标 0、容差 navigation.tolerance_m）。
  没有新鲜的闭环读数只能 unverified；读数超出容差算 off_goal 失败、效果 contradicted。
- runtime 自己的看门狗：max_duration_s 超时（body.py）；no_progress_s 内读数没接近 NO_PROGRESS_M、或者一个新鲜
  读数都没有，按 no_progress 失败；后端在导航中途说不能用了按 navigation_unavailable、没响应按
  navigation_unresponsive 失败。
- 能力随后端上下线：后端不能用（未定位、栈没就绪、没响应）时 available 为假、带原因，提交回 unavailable；下线
  立即生效，重新上线要连续能用 AVAILABLE_HOLD_S，免得 capabilities.changed 来回跳。地名表空着时不提供这个能力
  （标准词表要求 place 的 enum 至少一项），地名表变了按描述符变化推 capabilities.changed。

到点后的朝向（navigation.face_on_arrival，默认关闭）
- 导航到点时的朝向取决于最后一段路径。需要面对标定方向拍照时，可按标定的航向校正。
- 设为 true 对所有地点生效，也可以只列出需要校正的地点。
- 开着时：到了、目标清了、停稳了、离目标在容差内以后，按后端读数里的朝向差（`Reading.yaw_error_rad`：现在的朝向到
  标这个地名时的朝向）原地转过去，和 rotate_relative 同一套（`turn_toward`，转的过程按 IMU 航向闭环），
  速度照样只经闸门。
  差不到 FACE_MIN_RAD 的不转；读数里没有朝向差（后端给不出、读数不新鲜或者不是闭环的）也不转。
- 转不到位（FACE_TIMEOUT_S）不算失败：place_reached 说的是到没到，按转之前的距离核验，`message` 里写明没转到位。
  转完不再读距离：对着黑着的房间、关着的门时定位会丢或者乱跳，那不是狗挪了地方。取消、停止、接管在转的时候来，
  和别的阶段一样收尾。

定位恢复
- 到点转向后相机视野改变，下一次出发可能无法定位。在 FACE_BACK_MAX_S 内先尝试转回原朝向。
- 定位丢失时，Seeker 最多按固定目标转四次，每次 90°，停稳后等 SEEK_PAUSE_S 让后端更新定位。
  定位恢复后继续导航。位姿跳变、状态尚不明确时，先停车等待，最长 SEEK_UNSURE_S。
- 恢复期间仍检查取消、停止和接管，速度受同一闸门约束。原地转身没有独立的障碍物检测，
  操作员须确保周围空间足够。如果地图无法识别当前区域，搜索结束后报告定位失败。
"""

from __future__ import annotations

import logging
import math
import re

from ..errors import RuntimeRejected
from ..navigation.backend import ARRIVED, LOCALIZATION_LOST, PLANNING_FAILED, STUCK, Step
from ..navigation.worker import STALE_S
from ..safety import readiness
from .motion import SETTLE_S, WALK_ENTRY_TIMEOUT_S, VelocityRunner, angle

log = logging.getLogger(__name__)

READING_MAX_AGE_S = 2.0     # 距离读数这么旧就当没有（重定位多久出一次读数，要和对方确认）
FUTURE_SLACK_S = 0.2        # 时间戳比这一拍的 now 晚一点（后端线程自己取的单调时钟）照常用；再晚是时钟不对
PROGRESS_PERIOD_S = 0.5     # action.state 的进度最多 2 Hz（契约上限 5 Hz）
NO_PROGRESS_M = 0.1         # 读数要比最好的近这么多才算接近
HALT_CONFIRM_S = 1.0        # 清目标后等后端确认停下的时限；大脑等取消确认 2 s（robot_brain cancel_timeout_s）
AVAILABLE_HOLD_S = 1.0      # 下线后连续能用这么久才重新上线
CODE = re.compile(r"^[a-z][a-z0-9_]*$")   # body/1 的 code
# 后端的结果 → action.end 的 code 和说明
FAILURES = {STUCK: ("no_progress", "卡住了，走不过去"), LOCALIZATION_LOST: ("localization_lost", "定位丢了"),
            PLANNING_FAILED: ("planning_failed", "规划不出路")}
# 别处结束这个动作的 code（取消、停止、租约、接管、VelocityRunner 的检查）→ 说明
MESSAGES = {"brain_cancel": "取消了", "stop": "收到停止，停下了", "lease_expired": "大脑的租约过期，停下了",
            "ownership_lost": "失去导航控制权，任务中断", "go2_status_stale": "go2 的状态过期了",
            "protective_crouch": "狗保护性蹲下了", "go2_feedback_invalid": "go2 的反馈不可用",
            "epoch_changed": "控制 epoch 变了", "walk_mode_lost": "走路档掉了", "heading_feedback_lost": "航向丢了",
            "walk_entry_timeout": "等不到进入走路档", "runner_state_lost": "动作状态丢了"}
UNRESPONSIVE = f"导航模块 {STALE_S:g} s 没有响应"
# 原地找位置（模块说明）
# 到点后的朝向（模块说明）：差这么多以内不转（两次到点的朝向本来就差几度，小角度转身还容易来回找）；转到这么准；
# 这么久没转到位就不转了。180° 按 0.6 rad/s 要 5.2 s，加停稳。
FACE_MIN_RAD, FACE_TOLERANCE_RAD, FACE_TIMEOUT_S = math.radians(10.0), 0.07, 15.0
FACE_BACK_MAX_S = 120.0     # 转之前的朝向记这么久：下一次出发没定位上时先转回去（模块说明「到点后的朝向」）
SEEK_TURNS, SEEK_TURN_RAD = 4, math.pi / 2   # 最多转几次、每次转多少（逆时针）；4 × 90° 正好一圈，回到原来的朝向
# 全局定位结果可能滞后超过一秒，每次停稳后给后端留出多个采样周期。
SEEK_PAUSE_S = 2.0
# 搜索只需要改变视角。放宽容差以减少负载较高时的反复修正，目标按固定角度递增。
SEEK_TOLERANCE_RAD = 0.2
SEEK_LEG_TIMEOUT_S = 12.0   # 一次 90° 这么久还没转到位：转不动
# 里程计重置后，定位状态可能晚于位姿跳变数秒才更新。状态不明时停车等待。
SEEK_UNSURE_S = 8.0
SEEK_EN_ROUTE_ROUNDS = 3    # 一个 navigate_place 路上最多找几轮（每次定位丢了找一轮；免得在认不出的地段一直转）
SEEK_MAX_S = 60.0           # relocalize 的最长时长：4 ×（转 2.6～3.5 s + 停 2 s）约 22 s，留了余量
SEEK_LOST = (f"原地转了一圈（{SEEK_TURNS} 次、每次停 {SEEK_PAUSE_S:g} s），导航还是没认出位置："
             "请人用遥控带我走一走，认出位置以后再试")


class Seeker:
    """原地找位置（模块说明）。和 VelocityRunner 一起用；要有 self.worker。状态在 track['seek']。"""

    def settle_reason(self, raw, now):
        """对外的不能用的原因（self._reason）：下线立即生效，重新上线要连续能用 AVAILABLE_HOLD_S。"""
        if raw is not None or not self._seen:
            self._reason, self._ok_since, self._seen = raw, None, True
        elif self._reason is not None:
            if self._ok_since is None:
                self._ok_since = now
            elif now - self._ok_since >= AVAILABLE_HOLD_S:
                self._reason = None

    @staticmethod
    def new_seek(back=None):
        # turns：转完了几次（到 SEEK_TURNS 为止）；started：开始了几次（转到一半认出来的那次也算，记进动作记录）
        # back：先转回这个朝向（IMU 航向，rad）再看定位，不算在 SEEK_TURNS 里（模块说明「到点后的朝向」）
        return dict(turns=0, started=0, target=None, base=None, leg_started=None, paused_at=None, found_at=None,
                    unsure_since=None, back=back, backing=False)

    def seek(self, record, track, t, service, now):
        """每拍调一次。还在找回 None；否则 'found'（定位上了、停稳了）、'lost'（转完一圈还没上）、
        'unavailable'（后端 SEEK_UNSURE_S 都说不上定位：栈没在跑、位姿不可信）、'unresponsive'、'turn_timeout'。"""
        s, sample = track['seek'], self.worker.sample()
        record['seek_turns'] = s['started']
        if not self.worker.fresh(sample):
            self.command(record, track, service, now, 0.0, 0.0, 0.0)
            return 'unresponsive'
        if sample.localized is True:
            # 认出来了（可能正转到一半）：出零，停稳 SETTLE_S 还定位着才算
            self.command(record, track, service, now, 0.0, 0.0, 0.0)
            if not readiness.stopped(t, now):
                s['found_at'] = None
                return None
            if s['found_at'] is None:
                s['found_at'] = now
            return 'found' if now - s['found_at'] >= SETTLE_S else None
        s['found_at'] = None
        if sample.localized is None:
            # 说不上：先停着等一会儿（正转到一半的这一次不算它的时间），一直说不上才结束
            self.command(record, track, service, now, 0.0, 0.0, 0.0)
            track.update(holding=False, settled_at=None)
            if s['unsure_since'] is None:
                s['unsure_since'] = now
            return 'unavailable' if now - s['unsure_since'] > SEEK_UNSURE_S else None
        if s['unsure_since'] is not None:
            if s['leg_started'] is not None:
                s['leg_started'] += now - s['unsure_since']
            s['unsure_since'] = None
        if s['paused_at'] is not None:
            # 转完了，停着让导航认：到时间还没上就转下一次
            self.command(record, track, service, now, 0.0, 0.0, 0.0)
            if now - s['paused_at'] < SEEK_PAUSE_S:
                return None
            if s['turns'] >= SEEK_TURNS:
                return 'lost'
            s.update(paused_at=None, base=s['target'], target=None)
        if s['target'] is None:
            base = track['heading'] if s['base'] is None else s['base']   # 接着上一次的目标转，误差不累加
            back, s['back'] = s['back'], None
            turn = None if back is None else angle(back - track['heading'])
            if turn is not None and abs(turn) >= FACE_MIN_RAD:
                s.update(target=track['heading'] + turn, leg_started=now, started=s['started'] + 1, backing=True)
                log.info("%s：还没定位上，先转回上次到点时的朝向（%+.0f°）", record['action_key'], math.degrees(turn))
                service.progress(record, {'message': '还没认出位置，先转回刚才来的方向'})
            else:
                s.update(target=base + SEEK_TURN_RAD, leg_started=now, started=s['started'] + 1)
                log.info("%s：还没定位上，原地找位置：转第 %d 次", record['action_key'], s['started'])
                service.progress(record, {'message': f'还没认出位置，原地转着找（第 {s["started"]} 次）'})
            record['seek_turns'] = s['started']
            track.update(holding=False, settled_at=None, tolerance=SEEK_TOLERANCE_RAD)
        if now - s['leg_started'] > SEEK_LEG_TIMEOUT_S:
            self.command(record, track, service, now, 0.0, 0.0, 0.0)
            return 'turn_timeout'
        if self.turn_toward(record, track, t, service, now, s['target']):
            s.update(turns=s['turns'] + (0 if s['backing'] else 1), paused_at=track['held_since'], backing=False)
        return None

    def seek_detail(self, track):
        s = track['seek']
        left = math.degrees(abs(s['target'] - track['heading'])) if s['target'] is not None else 0.0
        return f"原地找位置第 {s['started']} 次转身 {SEEK_LEG_TIMEOUT_S:g} s 没转到位，还差 {left:.0f}°"


class NavigateRunner(Seeker, VelocityRunner):
    capability_id = 'navigate_place'
    max_drift_m = None
    tolerates_heading_reset = True   # 导航按导航栈自己的位姿走，不靠 go2 的 IMU 航向（见 motion.py）

    def __init__(self, worker, settings):
        """worker：navigation/worker.py 的 BackendWorker。"""
        super().__init__()
        self.worker, self.settings = worker, settings
        self.face_back = None    # 上一次到点转身之前的朝向 {heading, at}（模块说明「到点后的朝向」）
        self._places: list[str] = []
        self._reason: str | None = None     # 对外的不能用的原因（下线立即、上线去抖）
        self._seen = False
        self._ok_since: float | None = None

    # ---- 能力描述和上下线 ----

    def _status(self):
        """(地名表, 不能用的原因)，按后端最新的快照；快照旧了是没响应，地名表留着上一份。"""
        s = self.worker.sample()
        if not self.worker.fresh(s):
            return self._places, UNRESPONSIVE
        places = list(s.places) or self._places   # 后端一时答不上来，地名表留着上一份
        if not places:
            return places, '导航模块还没给出地名表'
        if s.localized is False:
            return places, None   # 只差定位：照常接，开始时先原地找位置（模块说明）
        return places, s.reason

    def refresh(self, now):
        """拿着 body.lock 调（节拍、提交）。还没问到过后端时不算数：起来时不去抖。"""
        if self.worker.sample().at == -math.inf:
            return
        self._places, raw = self._status()
        self.settle_reason(raw, now)

    def unavailable_reason(self):
        return self._reason

    def describe(self):
        """地名表空着时是 None：不提供这个能力。"""
        if not self._places:
            return None
        s = self.settings
        return dict(capability_id=self.capability_id, standard_id='motion.navigate_place', version='1', kind='motion',
            title='去一个地方',
            description=f'走到一个有名字的地方后停住，地名只能用 place 列出的。路线规划、重定位和避障由导航模块做，'
                        f'速度经本体的闸门限幅；停下后按定位量到目标的距离，{s.tolerance_m:g} m 以内算到达'
                        + self._face_words(s.face_on_arrival)
                        + ('。出发时还没认出位置、或者路上定位丢了，会自己先原地转着找（每次最多一圈），认出来再接着走'
                           if self.worker.seeks else ''),
            risk_class=s.risk_class,
            input_schema=dict(type='object', properties={
                'place': {'type': 'string', 'enum': list(self._places), 'description': '地名'}},
                required=['place'], additionalProperties=False),
            expected_effects=['place_reached'], resumable=True, max_duration_s=s.max_duration_s)

    # ---- 开始 ----

    def first_phase(self):
        return 'starting'

    def begin(self, record, parameters, heading, now):
        if set(parameters) != {'place'}:
            raise RuntimeRejected('invalid_parameters')
        place = parameters['place']
        places, reason = self._status()
        if reason is not None:
            raise RuntimeRejected('navigation_unavailable')
        if place not in self._places or place not in places:
            raise RuntimeRejected('unknown_place')       # 地名表在描述符发出以后变了
        if self.worker.moving():
            raise RuntimeRejected('navigation_still_moving')   # 上一个目标还没清掉：先停止
        self.worker.watch(place)
        record.update(place=place, distance_to_goal_m=None, distance_source=None, distance_closed_loop=False)
        return dict(place=place, start_token=None, initial=None, best=None, best_at=now, reading_at=now,
                    progress_at=-math.inf, arrived_at=None, arrive_token=None, halting=None, seek=None, sought=False,
                    reseeks=0, resume=None, face=None)

    # ---- 节拍 ----

    def poll(self, record, service, now):
        if record['terminal']:
            return
        track = self.tracks.get(record['action_key'])
        if track is not None and track['halting'] is not None:
            self._halting(record, track, service, now)
            return
        super().poll(record, service, now)

    def step(self, record, track, t, service, now):
        if record['phase'] == 'starting':
            self._start_backend(record, track, service, now)
        elif record['phase'] == 'locating':
            self._locate(record, track, t, service, now)
        elif record['phase'] == 'arriving':
            self._arrive(record, track, t, service, now)
        elif record['phase'] == 'facing':
            self._face(record, track, t, service, now)
        else:
            self._navigate(record, track, service, now)

    def _start_backend(self, record, track, service, now):
        self.command(record, track, service, now, 0.0, 0.0, 0.0)
        if track['start_token'] is None:
            if service.latch.latched or service.gate.action_key != record['action_key']:
                return   # 停止、租约过期、接管正在关这个动作：不再设目标，等它们结束这个动作
            sample = self.worker.sample()
            if not track['sought'] and self.worker.fresh(sample) and sample.localized is False:
                # 只差定位：先原地找位置（一个动作只找一轮），定位上了再回来设目标
                back, self.face_back = self.face_back, None
                fresh = back is not None and now - back['at'] <= FACE_BACK_MAX_S
                track.update(seek=self.new_seek(back['heading'] if fresh else None), sought=True)
                service.update(record, phase='locating')
                return
            track.update(start_token=self.worker.start(track['place']), start_posted=now)
            return
        result = self.worker.start_result(track['start_token'])
        if result is None:
            if now - track['start_posted'] > STALE_S:
                self.finish(record, service, 'failed', 'navigation_unresponsive', now,
                            message=self._say(track, UNRESPONSIVE))
            return
        if result != 'ok':
            code, text = result
            self.finish(record, service, 'failed', self._code(code), now, message=self._say(track, text or code))
            return
        track.update(best_at=now, reading_at=now)
        service.update(record, phase='navigating', navigation_started_at=now)

    def _locate(self, record, track, t, service, now):
        outcome = self.seek(record, track, t, service, now)
        if outcome is None:
            return
        resume = track['resume']   # 路上定位丢了才有（_seek_en_route）：当时的 code、说明
        if outcome == 'found':
            log.info("去「%s」：转了 %d 次，定位上了，%s", track['place'], track['seek']['started'],
                     '出发' if resume is None else '接着走')
            track.update(seek=None, start_token=None, resume=None)
            service.update(record, phase='starting')
        elif outcome == 'lost':
            text = SEEK_LOST if resume is None else f"路上{resume['text']}，{SEEK_LOST}"
            self.finish(record, service, 'failed', 'localization_lost', now, message=self._say(track, text))
        elif outcome == 'unavailable' and resume is not None:
            # 后端一直说不上定位：找不了，照路上交回来的原因结束
            self.finish(record, service, 'failed', resume['code'], now,
                        message=self._say(track, resume['text'], resume['detail']))
        elif outcome == 'turn_timeout':
            self.finish(record, service, 'failed', 'timeout', now, message=self._say(track, self.seek_detail(track)))
        elif outcome == 'unresponsive':
            self.finish(record, service, 'failed', 'navigation_unresponsive', now,
                        message=self._say(track, UNRESPONSIVE))
        else:
            reason = self.worker.sample().reason or '导航模块说不上定位'
            self.finish(record, service, 'failed', 'navigation_unavailable', now,
                        message=self._say(track, f'导航不能用了：{reason}'))

    def _navigate(self, record, track, service, now):
        sample = self.worker.sample()
        if not self.worker.fresh(sample):
            self.finish(
                record, service, "failed", "navigation_unresponsive", now, message=self._say(track, UNRESPONSIVE)
            )
            return
        if sample.active != track['start_token']:
            self.finish(record, service, 'failed', 'navigation_error', now,
                        message=self._say(track, '导航模块的目标被别处清掉了'))
            return
        step, reading = sample.step or Step(), self._read(record, track, now)
        if step.outcome == ARRIVED:
            # 规划器到点后会一直保持位置：先出零、清目标，再等确认和停稳
            self.command(record, track, service, now, 0.0, 0.0, 0.0)
            track.update(arrived_at=now, settled_at=None, arrive_token=self.worker.clear())
            service.update(record, phase='arriving')
            return
        if step.outcome is not None:
            code, text = FAILURES.get(step.outcome, (self._code(step.outcome), f'导航模块报 {step.outcome}'))
            if step.outcome == LOCALIZATION_LOST and self._seek_en_route(record, track, service, now, sample,
                                                                        code, text, step.message):
                return
            self.finish(record, service, 'failed', code, now, message=self._say(track, text, step.message))
            return
        if sample.reason is not None:
            self.finish(record, service, 'failed', 'navigation_unavailable', now,
                        message=self._say(track, f'导航不能用了：{sample.reason}'))
            return
        if reading is not None:
            track['reading_at'] = now
            if track['initial'] is None:
                track['initial'] = reading.distance_m
            if track['best'] is None or reading.distance_m < track['best'] - NO_PROGRESS_M:
                track['best'], track['best_at'] = reading.distance_m, now
        limit = self.settings.no_progress_s
        if now - track['reading_at'] > limit:
            self.finish(record, service, 'failed', 'no_progress', now,
                        message=self._say(track, f'{limit:g} s 没有到目标的读数，看不出有没有走近'))
            return
        if now - track['best_at'] > limit:
            self.finish(
                record,
                service,
                "failed",
                "no_progress",
                now,
                message=self._say(
                    track,
                    f"{limit:g} s 没有走近，还差 {reading.distance_m:.1f} m" if reading else f"{limit:g} s 没有走近",
                ),
            )
            return
        velocity = step.velocity or (0.0, 0.0, 0.0)
        age = now - (sample.at if step.stamp is None else step.stamp)
        if -FUTURE_SLACK_S <= age < 0:
            age = 0.0
        if step.relay and step.velocity is not None and service.relaying(record, now):
            # 后端的控制器比节拍快（pct 100 Hz）：它的每一条已经在后端的线程里过闸门发出去了（safety/output.py 的
            # relay），这一拍只续许可，不再插一条更旧的
            service.allow_relay(record, now)
            track['commanded'] = (float(velocity[0]), float(velocity[1]))
        else:
            # 没在直通（刚开始、控制器停发了、后端不支持）或者这一拍是停：照旧自己发，发了许可就撤了
            self.command(record, track, service, now, *map(float, velocity), command_age_s=age)
            if step.relay and step.velocity is not None:
                service.allow_relay(record, now)
        self._report(record, track, service, now, reading)

    def _seek_en_route(self, record, track, service, now, sample, code, text, detail):
        """路上定位丢了（模块说明「原地找位置」）：出零、清掉目标，转去 locating 找一轮；认出来以后 _locate
        回到 starting
        设同一个目标。回 False 是不找，照原来的失败结束：后端不支持、这个动作的轮数用完了、后端说定位着（说法对不上，
        不猜）、停止 / 租约过期 / 接管正在关这个动作。"""
        if (not self.worker.seeks or sample.localized is True or track['reseeks'] >= SEEK_EN_ROUTE_ROUNDS
                or service.latch.latched or service.gate.action_key != record['action_key']):
            return False
        self.command(record, track, service, now, 0.0, 0.0, 0.0)
        self.worker.clear()     # 先投递清目标，认出来以后的设目标排在它后面（worker 按投递的顺序做）
        track['reseeks'] += 1
        # best 清掉：重新定位以后到目标的读数可能变，"有没有走近"从新读数算起
        track.update(seek=self.new_seek(), start_token=None, best=None,
                     resume=dict(code=code, text=text, detail=detail))
        record['seek_rounds'] = track['reseeks']
        log.warning("去「%s」：路上%s（%s），先原地找位置（这个动作路上第 %d 轮，最多 %d 轮）", track['place'], text,
                    detail or '后端没给说明', track['reseeks'], SEEK_EN_ROUTE_ROUNDS)
        service.progress(record, {'message': f'路上{text}，先原地找位置'})
        service.update(record, phase='locating')
        return True

    def _arrive(self, record, track, t, service, now):
        self.command(record, track, service, now, 0.0, 0.0, 0.0)
        confirmed = self.worker.confirmed(track['arrive_token'])
        if not confirmed and now - track['arrived_at'] > HALT_CONFIRM_S:
            self.finish(record, service, 'failed', 'cancel_timeout', now,
                        message=self._say(track, f'到了，但导航模块的目标 {HALT_CONFIRM_S:g} s 内没确认清掉'))
            return
        if not confirmed or not readiness.stopped(t, now):
            track['settled_at'] = None
            return
        if track['settled_at'] is None:
            track['settled_at'] = now
        if now - track['settled_at'] < SETTLE_S:
            return
        reading = self._read(record, track, now)
        tolerance = self.settings.tolerance_m
        if reading is not None and reading.closed_loop and reading.distance_m > tolerance:
            self.finish(record, service, 'failed', 'off_goal', now, message=self._say(
                track, f'导航说到了，但定位量得离目标还有 {reading.distance_m:.2f} m（容差 {tolerance:g} m）'))
            return
        turn = self._face_turn(track, reading) if track['face'] is None else None
        if turn is not None:
            # 到了、停稳了：原地转到标这个地名时的朝向（模块说明「到点后的朝向」）。目标 = 现在的 IMU 航向 + 朝向差
            track['face'] = dict(target=track['heading'] + turn, turn=turn, started=now, distance_m=reading.distance_m)
            self.face_back = dict(heading=track['heading'], at=now)   # 转过去丢了定位的话，下一次出发先转回这里
            track.update(holding=False, settled_at=None, tolerance=FACE_TOLERANCE_RAD)
            record['face_turn_deg'] = round(math.degrees(turn), 1)
            log.info("%s：到了「%s」，原地转 %+.0f° 到标它时的朝向", record['action_key'], track['place'],
                     math.degrees(turn))
            service.update(record, phase='facing')
            return
        found = f'，离目标 {reading.distance_m:.2f} m' if reading is not None else '（没有闭环读数，核验不了）'
        self.finish(record, service, 'succeeded', 'completed', now, message=self._say(track, '到了' + found))

    @staticmethod
    def _face_words(face):
        how = '原地转到标这个地名时的朝向（标的时候面朝哪，到了就面朝哪），不用再另外转身'
        if face is True:
            return '。到了以后' + how
        if face:
            return '。到了' + ''.join(f'「{n}」' for n in face) + '以后' + how + '；别的地名到了不转'
        return ''

    def _face_turn(self, track, reading):
        """到点后要转多少（rad，逆时针为正）；不用转、算不出是 None。"""
        face = self.settings.face_on_arrival
        if not (face is True or (face and track['place'] in face)) or reading is None or not reading.closed_loop:
            return None
        turn = reading.yaw_error_rad
        return None if turn is None or abs(turn) < FACE_MIN_RAD else float(turn)

    def _face(self, record, track, t, service, now):
        f = track['face']
        done = self.turn_toward(record, track, t, service, now, f['target'])
        if not done and now - f['started'] <= FACE_TIMEOUT_S:
            return
        self.command(record, track, service, now, 0.0, 0.0, 0.0)
        left = math.degrees(abs(f['target'] - track['heading']))
        turned = math.degrees(f['turn']) - math.copysign(left, f['turn']) if not done else math.degrees(f['turn'])
        record.update(faced=done, face_turned_deg=round(turned, 1))
        found = f"，离目标 {f['distance_m']:.2f} m"       # 转之前量的：转完不再读（模块说明）
        if done:
            note = f'，已经转到标它时的朝向（转了 {abs(turned):.0f}°）'
        else:
            log.warning("%s：到了「%s」，%g s 没转到标它时的朝向，还差 %.0f°", record['action_key'], track['place'],
                        FACE_TIMEOUT_S, left)
            note = f'，但没转到标它时的朝向（{FACE_TIMEOUT_S:g} s 没转到位，还差 {left:.0f}°）'
        self.finish(record, service, 'succeeded', 'completed', now, message=self._say(track, '到了' + found + note))

    # ---- 结束 ----

    def cancel(self, record, reason, service):
        track = self.tracks.get(record['action_key'])
        if record['terminal'] or (track is not None and track['halting'] is not None):
            return   # 已经在收尾，等它结束
        self.finish(record, service, 'canceled', reason, service.clock())

    def abort(self, record, code, service, state='canceled'):
        """停止、接管、超时：和取消一样收尾。已经在收尾的接着收（节拍超时后只走这里，不再 poll）。"""
        if record['terminal']:
            return
        now, track = service.clock(), self.tracks.get(record['action_key'])
        if track is not None and track['halting'] is not None:
            self._halting(record, track, service, now)
            return
        self.finish(record, service, state, code, now)

    def finish(self, record, service, state, code, now, message=None, **fields):
        """出零、关闸、投递清目标，然后等后端确认（halting）。不在这里调后端：拿着 body.lock。"""
        service.halt(now, 'action_' + state)
        service.gate.close('action_' + state)
        token = self.worker.clear()
        if message is None:
            message = self._default_message(record, code, service, now)
        track = self.tracks.get(record['action_key'])
        if track is None:   # 动作状态丢了：确认不了，照实结束
            self._end(record, service, state, code, now, message, token, fields)
            return
        track['halting'] = dict(state=state, code=code, message=message, since=now, token=token, fields=fields)
        service.update(record, phase='halting', **({'state': 'canceling'} if state == 'canceled' else {}))

    def _halting(self, record, track, service, now):
        """等后端确认目标清掉了；到时限还没确认就照实报 halted 为假，大脑会升级为停止。"""
        service.halt(now, 'action_halting')
        h = track['halting']
        if not self.worker.confirmed(h['token']) and now - h['since'] < HALT_CONFIRM_S:
            return
        self._end(record, service, h['state'], h['code'], now, h['message'], h['token'], h['fields'])

    def _end(self, record, service, state, code, now, message, token, fields):
        track = self.tracks.pop(record['action_key'], None)
        if track is not None and state != 'succeeded':
            self._read(record, track, now)   # 停下时到目标的距离，核验用（到点的已经读过）
        self.worker.watch(None)
        halted = not service.output.moving() and self.worker.confirmed(token)
        if not halted:
            log.warning("导航动作 %s 结束时运动来源没确认停下：速度 %s，导航后端在动 %s", record['action_key'],
                        service.output.moving(), self.worker.moving())
            if state == 'succeeded':   # body/1：succeeded 必须 halted
                state, code = 'failed', 'cancel_timeout'
                message = f'去「{record.get("place", "")}」：到了，但导航模块没确认停下'
        service.update(record, state=state, code=code, finished_at=now, halted=halted, message=message, **fields)

    # ---- 读数、进度、核验 ----

    def _read(self, record, track, now):
        """到地名的距离：新鲜的才算（类型 worker 查过），记进动作记录（核验用）；不然记成没有。"""
        sample = self.worker.sample()
        r = sample.reading if sample.watch == track['place'] and self.worker.fresh(sample) else None
        if r is None or not -FUTURE_SLACK_S <= now - r.at <= READING_MAX_AGE_S:
            record.update(distance_to_goal_m=None, distance_source=None, distance_closed_loop=False)
            return None
        record.update(distance_to_goal_m=round(float(r.distance_m), 3), distance_source=r.source or 'navigation',
                      distance_closed_loop=r.closed_loop)
        return r

    def _report(self, record, track, service, now, reading):
        if reading is None or now - track['progress_at'] < PROGRESS_PERIOD_S:
            return
        track['progress_at'] = now
        progress = {'message': f'离「{track["place"]}」还有 {reading.distance_m:.1f} m',
                    'distance_to_goal_m': round(float(reading.distance_m), 2)}
        if track['initial']:
            progress['fraction'] = round(min(1.0, max(0.0, 1.0 - reading.distance_m / track['initial'])), 2)
        service.progress(record, progress)

    def effects(self, record, open_loop):
        """place_reached：停下时到目标的距离，目标 0、容差 tolerance_m；verified
        要新鲜的闭环读数（契约「效果核验」）。"""
        tolerance = self.settings.tolerance_m
        e = {'effect': 'place_reached', 'target': {'distance_to_goal_m': 0},
             'tolerance': {'distance_to_goal_m': tolerance}}
        reading, source = record.get('distance_to_goal_m'), record.get('distance_source')
        if open_loop or reading is None:
            return [dict(e, verdict='unverified', evidence=[{'source': 'navigation_report', 'closed_loop': False}])]
        measured = {'distance_to_goal_m': reading}
        if not record.get('distance_closed_loop'):
            return [dict(e, verdict='unverified', evidence=[{'source': source, 'closed_loop': False,
                                                              'measured': measured}])]
        return [dict(e, verdict='verified' if reading <= tolerance else 'contradicted',
                     evidence=[{'source': source, 'closed_loop': True, 'measured': measured}])]

    # ---- 说明 ----

    @staticmethod
    def _code(code):
        return code if isinstance(code, str) and CODE.match(code) else 'navigation_error'

    @staticmethod
    def _say(track, text, detail=''):
        return f'去「{track["place"]}」：{text}' + (f'（{detail}）' if detail else '')

    def _default_message(self, record, code, service, now):
        place = record.get('place', '')
        if code in ('ownership_lost', 'protective_crouch'):
            status = service.link.status()
            if service.ownership.fresh(status, now) and (status.protective_crouch or status.mode == 'passive'):
                reason = service.ownership.reason(status).removeprefix('protective crouch complete; cause: ')
                if reason.startswith('walking tilt exceeded'):
                    return f'去「{place}」途中机身倾斜过大，触发保护，导航中断。请先检查机身。'
                if reason == 'user requested passive':
                    return f'去「{place}」途中收到休眠或制动请求，导航取消。'
                if status.protective_crouch:
                    return f'去「{place}」途中触发保护蹲下，导航中断。'
        if code == 'timeout':
            return f'去「{place}」：超过 {self.settings.max_duration_s:g} s 还没到'
        return f'去「{place}」：{MESSAGES.get(code, "停下了（" + code + "）")}'


class RelocalizeRunner(Seeker, VelocityRunner):
    """relocalize：原地找位置（模块说明），大脑直接调的那个。runtime 自己的能力，没有 standard_id；效果 x-localized：
    结束时导航定位着。本来就定位着的不转，直接成功。"""

    capability_id = 'relocalize'
    max_drift_m = None               # 定位上的那一刻世界位姿会跳（对方校正了 map→odom），不是狗挪了
    tolerates_heading_reset = True   # 转多少度不要紧，IMU 航向跳了重新对齐、接着转（见 motion.py）

    def __init__(self, worker):
        super().__init__()
        self.worker = worker
        self._reason: str | None = None
        self._seen = False
        self._ok_since: float | None = None

    def _status(self):
        s = self.worker.sample()
        if not self.worker.fresh(s):
            return UNRESPONSIVE
        if s.localized is None:
            return s.reason or '导航模块现在说不上定位'
        return None

    def refresh(self, now):
        if self.worker.sample().at == -math.inf:
            return
        self.settle_reason(self._status(), now)

    def unavailable_reason(self):
        return self._reason

    def describe(self):
        """后端不支持（没有 localized()）、或者还没问到过后端：不提供。"""
        if not self.worker.seeks or not self._seen:
            return None
        return dict(capability_id=self.capability_id, version='1', kind='motion', title='原地找位置',
            description=f'导航认不出自己在哪时用：原地每次逆时针转 90 度、停 {SEEK_PAUSE_S:g} 秒让导航重新认位置，'
                        f'认出来就停，最多转 {SEEK_TURNS} 次（一圈）。已经认得位置时不转。周围要有转身的空间',
            risk_class='normal', input_schema=dict(type='object', properties={}, additionalProperties=False),
            expected_effects=['x-localized'], resumable=True, max_duration_s=SEEK_MAX_S + WALK_ENTRY_TIMEOUT_S)

    def first_phase(self):
        return 'locating'

    def begin(self, record, parameters, heading, now):
        if parameters:
            raise RuntimeRejected('invalid_parameters')
        if self._status() is not None:
            raise RuntimeRejected('navigation_unavailable')
        record.update(localized=None, seek_turns=0)
        return dict(seek=self.new_seek())

    def step(self, record, track, t, service, now):
        outcome = self.seek(record, track, t, service, now)
        if outcome is None:
            return
        turns = track['seek']['started']
        if outcome == 'found':
            self.finish(record, service, 'succeeded', 'completed', now, localized=True,
                        message=f'转了 {turns} 次，认出位置了' if turns else '已经认得位置，没有转')
        elif outcome == 'lost':
            self.finish(record, service, 'failed', 'localization_lost', now, localized=False, message=SEEK_LOST)
        elif outcome == 'turn_timeout':
            self.finish(record, service, 'failed', 'timeout', now, message=self.seek_detail(track))
        elif outcome == 'unresponsive':
            self.finish(record, service, 'failed', 'navigation_unresponsive', now, message=UNRESPONSIVE)
        else:
            self.finish(record, service, 'failed', 'navigation_unavailable', now,
                        message=f"导航不能用了：{self.worker.sample().reason or '导航模块说不上定位'}")

    def effects(self, record, open_loop):
        """x-localized：结束时导航报的定位（闭环：对方的定位状态）。没问到（取消、超时）只能 unverified。"""
        e = {'effect': 'x-localized', 'target': {'localized': True}}
        found = record.get('localized')
        if open_loop or found is None:
            return [
                dict(e, verdict="unverified", evidence=[{"source": "navigation_localization", "closed_loop": False}])
            ]
        return [dict(e, verdict='verified' if found else 'contradicted',
                     evidence=[{'source': 'navigation_localization', 'closed_loop': True,
                                'measured': {'localized': found, 'turns': record.get('seek_turns', 0)}}])]
