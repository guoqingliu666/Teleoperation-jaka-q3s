"""Native, read-only voice page. Does not import audio capture, ROS or robot SDKs."""
import json
import math
import os
import time
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtNetwork, QtWidgets as W

VOICE_ROOT = Path(os.environ.get('V3_VOICE_ROOT', str(Path(__file__).resolve().parents[2] / 'Voice_control')))


def text_label(text='', name='muted'):
    widget = W.QLabel(text); widget.setObjectName(name)
    widget.setWordWrap(True); widget.setTextFormat(QtCore.Qt.PlainText)
    return widget


def valid_snapshot(data):
    if not isinstance(data, dict) or data.get('v') != 1 or data.get('type') != 'voice_snapshot': return False
    if type(data.get('model_ready')) is not bool or not isinstance(data.get('model_error',''),str): return False
    if not isinstance(data.get('sessions'), list) or len(data['sessions']) > 8: return False
    seen = set()
    for row in data['sessions']:
        if not isinstance(row, dict): return False
        for key in ('session_id','client_id'):
            if not isinstance(row.get(key), str) or not 1 <= len(row[key]) <= 80: return False
        if row['session_id'] in seen: return False
        seen.add(row['session_id'])
        for key in ('detail','transport'):
            if not isinstance(row.get(key,''),str): return False
        if 'waveform_reset' in row and type(row['waveform_reset']) is not bool: return False
        for key in ('rms','peak'):
            if not isinstance(row.get(key,0),(int,float)) or not math.isfinite(row.get(key,0)) or not 0<=row.get(key,0)<=1: return False
        if row.get('source') not in ('phone','demo','replay'): return False
        if row.get('phase') not in ('idle','recording','stopping','stopped','error','disconnected'): return False
        if type(row.get('connected')) is not bool: return False
        if row.get('audio_state') not in ('receiving','silence','no_audio'): return False
        if not isinstance(row.get('waveform'), list) or len(row['waveform']) > 150: return False
        for point in row['waveform']:
            if not isinstance(point,list) or len(point)!=3: return False
            if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in point): return False
            if not (0<=point[0]<=3000 and -1<=point[1]<=point[2]<=1): return False
        age = row.get('audio_age_ms')
        if age is not None and (not isinstance(age,(int,float)) or not math.isfinite(age) or age<0): return False
        if not isinstance(row.get('segments',[]),list) or len(row.get('segments',[]))>200: return False
        if type(row.get('text_version')) is not int or row['text_version']<0: return False
        for seg in row.get('segments',[]):
            if not isinstance(seg,dict) or seg.get('type') not in ('partial','final'): return False
            if not isinstance(seg.get('segment_id'),str) or len(seg['segment_id'])>128: return False
            if not isinstance(seg.get('text'),str) or len(seg['text'])>8192: return False
            if type(seg.get('revision')) is not int or seg['revision']<0: return False
    return True


class VoiceClient(QtCore.QObject):
    snapshot = QtCore.pyqtSignal(dict)
    status = QtCore.pyqtSignal(str)

    def __init__(self, parent=None, root=VOICE_ROOT):
        super().__init__(parent)
        self.root = Path(root); self.buffer = b''; self.enabled = False; self.received = 0.
        self.socket = QtNetwork.QLocalSocket(self)
        self.socket.connected.connect(self.authenticate)
        self.socket.readyRead.connect(self.read)
        self.socket.disconnected.connect(lambda: self.status.emit('语音服务连接中断，正在重连'))
        self.socket.errorOccurred.connect(lambda _: self.status.emit('PC 语音服务未连接'))
        self.timer = QtCore.QTimer(self); self.timer.setInterval(1500); self.timer.timeout.connect(self.connect)

    def start(self):
        self.enabled = True; self.timer.start(); self.connect()

    def connect(self):
        if not self.enabled: return
        if self.socket.state() == QtNetwork.QLocalSocket.ConnectedState:
            if time.monotonic()-self.received > 3: self.socket.abort()
            return
        if self.socket.state() == QtNetwork.QLocalSocket.ConnectingState: return
        self.buffer = b''; self.received = time.monotonic()
        self.socket.connectToServer(str(self.root/'.tmp/voice-observer.sock'))

    def authenticate(self):
        try: token = json.loads((self.root/'artifacts/private/auth.json').read_text())['token']
        except (OSError, ValueError, KeyError):
            self.socket.abort(); self.status.emit('未找到本机配对信息，请先启动 PC 语音服务'); return
        # This is the only client message. Opening/reconnecting never sends start.
        self.socket.write(json.dumps(dict(v=1, type='observe', token=token)).encode()+b'\n')

    def read(self):
        self.buffer += bytes(self.socket.readAll())
        if len(self.buffer) > 3*1024*1024:
            self.socket.abort(); self.buffer = b''; self.status.emit('观察数据超限'); return
        while b'\n' in self.buffer:
            raw, self.buffer = self.buffer.split(b'\n', 1)
            try:
                data = json.loads(raw)
                if not valid_snapshot(data):
                    raise ValueError('invalid snapshot')
                self.received = time.monotonic(); self.snapshot.emit(data)
            except (ValueError, TypeError, AttributeError):
                self.socket.abort(); self.status.emit('语音观察协议异常'); return

    def close(self):
        self.enabled = False; self.timer.stop(); self.socket.abort()


class Waveform(W.QWidget):
    """At most 150 signed PCM envelopes; repaint only when new observation arrives."""
    def __init__(self):
        super().__init__(); self.setMinimumSize(270, 208)
        self.points = []; self.state = '等待音频'; self.source = '手机音频'; self.rms = 0.
        self.setAccessibleName('PC 实际接收音频的最近三秒波形')
        self.setAttribute(QtCore.Qt.WA_TranslucentBackground)

    def set_audio(self, row, fresh):
        active = fresh and row.get('connected') and row.get('phase') == 'recording' and row.get('audio_state') in ('receiving','silence')
        points = row.get('waveform', []) if active else []
        self.points = [(age, lo, hi) for age, lo, hi in points[-150:]
                       if all(isinstance(v,(int,float)) and math.isfinite(v) for v in (age,lo,hi))
                       and 0 <= age <= 3000 and -1 <= lo <= hi <= 1]
        self.rms = row.get('rms', 0) if active else 0
        self.source = {'phone':'手机音频', 'replay':'样例音频回放', 'demo':'开发样例'}.get(row.get('source'), '手机音频')
        self.state = ('正在接收' if row.get('audio_state') == 'receiving' else '静音') if active else '等待音频'
        if not fresh: self.state = '连接中断' if row else '等待语音服务'
        elif row.get('phase') == 'stopped': self.state = '已停止'
        elif row.get('phase') == 'stopping': self.state = '收音已停止'
        elif row.get('phase') == 'disconnected': self.state = '连接中断'
        elif row.get('phase') == 'error': self.state = '输入已中断'
        elif row.get('phase') == 'recording': self.state = self.state if active else '暂未收到音频'
        if self.isVisible(): self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self); p.setRenderHint(QtGui.QPainter.Antialiasing)
        rect = QtCore.QRectF(self.rect()).adjusted(1,1,-1,-1)
        gradient = QtGui.QLinearGradient(0,0,self.width(),self.height())
        gradient.setColorAt(0, QtGui.QColor('#0c1e2d')); gradient.setColorAt(1, QtGui.QColor('#181b34'))
        p.setPen(QtGui.QPen(QtGui.QColor('#293a51'),1)); p.setBrush(gradient); p.drawRoundedRect(rect,16,16)
        font = QtGui.QFont('Noto Sans CJK SC'); font.setPixelSize(12); p.setFont(font)
        p.setPen(QtGui.QColor('#90b2c4')); p.drawText(24,34,'AUDIO INPUT')
        font.setPixelSize(19); font.setBold(True); p.setFont(font)
        p.setPen(QtGui.QColor('#edf9ff')); p.drawText(24,65,self.source)
        area = QtCore.QRectF(24,90,self.width()-48,self.height()-145)
        mid = area.center().y()
        p.setPen(QtGui.QPen(QtGui.QColor('#2a3e54'),1)); p.drawLine(QtCore.QPointF(area.left(),mid),QtCore.QPointF(area.right(),mid))
        gradient = QtGui.QLinearGradient(area.left(),0,area.right(),0)
        gradient.setColorAt(0,QtGui.QColor('#3ccad8')); gradient.setColorAt(.7,QtGui.QColor('#70e2f5')); gradient.setColorAt(1,QtGui.QColor('#9890ed'))
        path = QtGui.QPainterPath()
        # Fixed display gain x2. No auto normalisation which would amplify silence.
        for age, lo, hi in self.points:
            x = area.right() - age/3000*area.width()
            a = max(-1,min(1,hi*2)); b = max(-1,min(1,lo*2))
            path.moveTo(x,mid-a*area.height()/2); path.lineTo(x,mid-b*area.height()/2)
        if self.points:
            p.setPen(QtGui.QPen(QtGui.QColor(70,210,240,24),7)); p.drawPath(path)
            p.setPen(QtGui.QPen(QtGui.QBrush(gradient),1.6)); p.drawPath(path)
        font.setPixelSize(12); font.setBold(False); p.setFont(font)
        p.setPen(QtGui.QColor('#b1c9d8')); p.drawText(24,self.height()-25,self.state)
        p.setPen(QtGui.QColor('#7d95ae')); p.drawText(QtCore.QRectF(self.width()-170,self.height()-42,146,28),QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter,'最近 3 秒 · 固定增益 ×2')
        p.end()


class VoicePage(W.QWidget):
    def __init__(self, preview=False, parent=None):
        super().__init__(parent)
        self.rows = {}; self.selected = ''; self.session_id = ''; self.hidden_segments = set()
        self.last_received = 0.; self.service = False; self.ready = False; self.model_error = ''
        self.connection_detail = '等待 PC 语音服务'; self.final_text = ''; self.last_render = None
        self.setObjectName('voicePage')
        box = W.QVBoxLayout(self); box.setContentsMargins(0,0,0,0); box.setSpacing(18)
        box.addWidget(text_label('语音控制','heading'))
        box.addWidget(text_label('语音输入与实时转写 · PC 本地识别'))
        self.banner = text_label('开发样例 · 未连接真实手机','voiceBanner'); self.banner.setVisible(preview); box.addWidget(self.banner)
        content = W.QHBoxLayout(); content.setSpacing(24); box.addLayout(content,1)
        left = W.QWidget(); left.setMinimumWidth(290); left.setMaximumWidth(450)
        rail = W.QVBoxLayout(left); rail.setContentsMargins(0,0,0,0); rail.setSpacing(14)
        self.wave = Waveform(); rail.addWidget(self.wave)
        self.session_select = W.QComboBox(); self.session_select.setAccessibleName('选择音频会话'); self.session_select.currentIndexChanged.connect(self.select_session); rail.addWidget(self.session_select); self.session_select.hide()
        self.source_label = text_label('尚未连接手机','section'); rail.addWidget(self.source_label)
        self.status_labels = {}
        grid = W.QGridLayout(); grid.setHorizontalSpacing(14); grid.setVerticalSpacing(12)
        for i,(key,title) in enumerate((('phone','手机连接'),('audio','音频输入'),('asr','本地识别'))):
            grid.addWidget(text_label(title),i,0)
            value = text_label('等待','voiceStatus'); self.status_labels[key] = value; grid.addWidget(value,i,1)
        grid.setColumnStretch(1,1); rail.addLayout(grid)
        self.detail = text_label('在手机上连接 PC，然后点击“开始收音”。'); rail.addWidget(self.detail)
        rail.addStretch(1)
        rail.addWidget(text_label('收音由手机主动开启。\n打开页面或重新连接不会开启麦克风。'))
        content.addWidget(left, 1)
        card = W.QFrame(); card.setObjectName('voiceTranscript')
        transcript = W.QVBoxLayout(card); transcript.setContentsMargins(26,22,26,18); transcript.setSpacing(14)
        header = W.QHBoxLayout(); header.addWidget(text_label('实时转写','section')); header.addStretch()
        self.copy_button = W.QPushButton('复制'); self.copy_button.setAccessibleName('复制已确认文字'); self.copy_button.clicked.connect(self.copy_text)
        self.clear_button = W.QPushButton('清空'); self.clear_button.setToolTip('只清空当前页面的文字显示'); self.clear_button.clicked.connect(self.clear_text)
        header.addWidget(self.copy_button); header.addWidget(self.clear_button); transcript.addLayout(header)
        self.text = W.QPlainTextEdit(); self.text.setObjectName('voiceText'); self.text.setReadOnly(True)
        self.text.setAccessibleName('已确认的转写文字'); self.text.setPlaceholderText('你的声音，会在这里成为文字。\n\n连接手机并主动开始收音后，识别结果将实时出现。')
        self.text.setFrameShape(W.QFrame.NoFrame); self.text.setMinimumHeight(180)
        transcript.addWidget(self.text,1)
        self.partial = W.QPlainTextEdit(); self.partial.setObjectName('voicePartial'); self.partial.setReadOnly(True); self.partial.setFrameShape(W.QFrame.NoFrame); self.partial.setMaximumHeight(90); self.partial.setAccessibleName('正在识别的当前片段'); self.partial.hide(); transcript.addWidget(self.partial)
        footer = W.QHBoxLayout(); self.reading_state = text_label('等待第一句话'); footer.addWidget(self.reading_state,1)
        self.latest_button = W.QPushButton('回到最新'); self.latest_button.clicked.connect(self.go_latest); self.latest_button.hide(); footer.addWidget(self.latest_button); transcript.addLayout(footer)
        content.addWidget(card, 2)
        box.addWidget(text_label('仅显示语音与文字 · 不会触发机械臂或灵巧手动作 · 内容仅保留在内存中'))
        self.client = VoiceClient(self); self.client.snapshot.connect(self.ingest); self.client.status.connect(self.connection_lost)
        self.tick_timer = QtCore.QTimer(self); self.tick_timer.setInterval(100); self.tick_timer.timeout.connect(self.render)
        if not preview: self.client.start()
        self.render()

    def showEvent(self,event):
        super().showEvent(event); self.tick_timer.start(); self.render()

    def hideEvent(self,event):
        self.tick_timer.stop(); super().hideEvent(event)

    def set_theme(self, bg, card, fg, muted, border):
        self.setStyleSheet(f'''QWidget{{background:{bg};color:{fg};}}
            QLabel{{background:transparent;}}
            QPushButton{{background:{card};color:{fg};border:1px solid {border};border-radius:9px;padding:5px 14px;}}
            QPushButton:disabled{{background:{bg};color:{muted};border-color:{border};}}
            QFrame#voiceTranscript{{background:{card};border:1px solid {border};border-radius:16px;}}
            QFrame#voiceTranscript QLabel{{background:transparent;}}
            QPlainTextEdit#voiceText{{background:{card};color:{fg};border:0;padding:0;font-family:"Noto Sans CJK SC";font-size:18px;selection-background-color:#387be2;}}
            QPlainTextEdit#voicePartial{{background:transparent;color:#3989e8;font-family:"Noto Sans CJK SC";font-size:18px;border:0;padding:8px 0;}}
            QLabel#voiceBanner{{background:{card};color:#ac742c;border:1px solid {border};border-radius:9px;padding:9px 14px;}}
            QLabel#voiceStatus{{color:{fg};background:transparent;}}
            QLabel#muted{{color:{muted};background:transparent;}}
            QLabel#heading{{color:{fg};font-size:24px;}}
            QLabel#section{{color:{fg};font-size:15px;font-weight:600;}}''')

    def ingest(self, data):
        elapsed_ms = (time.monotonic()-self.last_received)*1000
        self.service = True; self.last_received = time.monotonic()
        self.ready = bool(data.get('model_ready')); self.model_error = data.get('model_error','')
        incoming = {}
        for row in data['sessions'][:8]:
            sid = row['session_id']; old = self.rows.get(sid, {})
            merged = dict(row)
            if not row.get('waveform_reset',True):
                history = [[age+elapsed_ms,lo,hi] for age,lo,hi in old.get('waveform',[]) if age+elapsed_ms < 3000]
                merged['waveform'] = (history+row.get('waveform',[]))[-150:]
            if 'segments' not in row: merged['segments'] = old.get('segments', [])
            elif old.get('text_version',-1) > row.get('text_version',0): merged['segments'] = old.get('segments', [])
            if 'segments' in row and 'segments' in old:
                previous = {seg['segment_id']:seg for seg in old['segments']}
                merged['segments'] = [previous[seg['segment_id']] if seg['segment_id'] in previous and
                    (previous[seg['segment_id']]['type']=='final' or previous[seg['segment_id']]['revision']>=seg['revision'])
                    else seg for seg in merged['segments']]
            incoming[sid] = merged
        old_client = self.rows.get(self.selected,{}).get('client_id')
        self.rows = incoming
        if self.selected not in self.rows:
            self.selected = next((sid for sid,r in incoming.items() if r.get('client_id') == old_client), '')
        if not self.selected:
            self.selected = next((sid for sid,r in incoming.items() if r.get('connected')), next(iter(incoming),''))
        with QtCore.QSignalBlocker(self.session_select):
            self.session_select.clear()
            for sid,r in incoming.items():
                source = {'phone':'手机','replay':'样例回放','demo':'开发样例'}.get(r.get('source'),'未知来源')
                self.session_select.addItem(source+' · '+r['client_id'][:8]+(' · 已断开' if not r['connected'] else ''),sid)
            self.session_select.setCurrentIndex(self.session_select.findData(self.selected))
        self.session_select.setVisible(len(incoming)>1)
        if self.isVisible(): self.render()

    def select_session(self, index):
        self.selected = self.session_select.itemData(index) or ''; self.render()

    def connection_lost(self, detail):
        self.service = False; self.connection_detail = detail; self.render()

    def render(self):
        row = self.rows.get(self.selected,{})
        fresh = self.service and time.monotonic()-self.last_received < 1.5
        if self.session_id != self.selected:
            self.session_id = self.selected; self.hidden_segments.clear(); self.final_text = ''; self.text.clear(); self.last_render = None
        age = row.get('audio_age_ms')
        if age is not None and age+(time.monotonic()-self.last_received)*1000 >= 500:
            row = dict(row,audio_state='no_audio')
        self.wave.set_audio(row,fresh)
        source = row.get('source')
        self.banner.setVisible(source in ('demo','replay'))
        self.banner.setText('样例音频回放 · 非手机麦克风输入' if source=='replay' else '开发样例 · 非真实手机验收')
        self.source_label.setText({'phone':'手机输入', 'replay':'本机样例回放', 'demo':'开发样例'}.get(source,'尚未连接手机'))
        connected = fresh and row.get('connected',False)
        phone = ('已连接 · '+('蓝牙' if row.get('transport')=='bluetooth' else 'Wi-Fi')) if connected else '尚未连接' if not row else '连接中断'
        if source in ('replay','demo'): phone = '未使用真实手机'
        if not fresh: phone = '状态未知 · 服务未连接'
        self.status_labels['phone'].setText(phone)
        phase = row.get('phase','idle')
        audio = {'idle':'已连接，未收音','recording':{'receiving':'正在收到音频','silence':'静音 · 仍有音频包','no_audio':'暂时没有音频'}.get(row.get('audio_state'),'等待音频'), 'stopping':'收音已停止','stopped':'已停止','disconnected':'连接中断','error':'输入异常'}.get(phase,'等待音频')
        self.status_labels['audio'].setText(audio if fresh and row else '等待输入')
        self.hidden_segments.intersection_update(s['segment_id'] for s in row.get('segments',[]))
        segments = [s for s in row.get('segments',[]) if s['segment_id'] not in self.hidden_segments]
        partials = [s['text'] for s in segments if s['type']=='partial']
        finals = [s['text'] for s in segments if s['type']=='final']
        asr = '服务未连接' if not fresh else ('未就绪' if not self.ready else '就绪 · 等待语音')
        if fresh and self.ready and row:
            if phase=='stopping': asr='等待最终结果'
            elif phase=='recording' and partials: asr='正在识别'
            elif phase=='recording' and row.get('audio_state')=='receiving': asr='正在处理音频'
            elif phase=='stopped': asr='已停止' if not row.get('interrupted') else '识别已中断'
            elif phase=='error': asr='识别异常'
        self.status_labels['asr'].setText(asr)
        self.detail.setText(self.connection_detail if not fresh else row.get('detail') or self.model_error or
            ('会话中断。重新连接后，请在手机上主动开始收音。' if row and not connected else
             '在手机上点击“开始收音”，这里会显示收到的声音。' if phase in ('idle','stopped') else '波形来自 PC 已接收的音频。'))
        final_text = '\n\n'.join(finals)
        if final_text != self.final_text:
            bar = self.text.verticalScrollBar(); following = bar.maximum()-bar.value() <= 8; position = bar.value()
            cursor = self.text.textCursor()
            # Only finals touch the reading area. Partial revisions never reflow it.
            if self.final_text and final_text.startswith(self.final_text+'\n\n'):
                append = QtGui.QTextCursor(self.text.document()); append.movePosition(QtGui.QTextCursor.End); append.insertText(final_text[len(self.final_text):])
            else: self.text.setPlainText(final_text)
            self.final_text = final_text
            if following: bar.setValue(bar.maximum())
            else: bar.setValue(min(position,bar.maximum())); self.latest_button.show()
            if cursor.hasSelection(): self.text.setTextCursor(cursor); bar.setValue(min(position,bar.maximum()))
        partial = '\n'.join(partials)
        if partial and (not fresh or phase in ('stopped','disconnected','error')): partial += '\n（未确认 · 识别中断）'
        if self.partial.toPlainText() != partial: self.partial.setPlainText(partial)
        self.partial.setVisible(bool(partial))
        self.reading_state.setText('正在识别…' if partials and connected and phase=='recording' else '等待最终结果…' if phase=='stopping' and fresh else f'{len(finals)} 段已确认' if finals else '等待第一句话')
        self.copy_button.setEnabled(bool(final_text)); self.clear_button.setEnabled(bool(segments))
        if self.text.verticalScrollBar().value() >= self.text.verticalScrollBar().maximum()-8: self.latest_button.hide()

    def go_latest(self):
        self.text.verticalScrollBar().setValue(self.text.verticalScrollBar().maximum()); self.latest_button.hide()

    def copy_text(self):
        W.QApplication.clipboard().setText(self.final_text)

    def clear_text(self):
        self.hidden_segments.update(s['segment_id'] for s in self.rows.get(self.selected,{}).get('segments',[]))
        self.final_text = ''; self.text.clear(); self.partial.clear(); self.latest_button.hide(); self.render()

    def close(self):
        self.tick_timer.stop(); self.client.close(); return super().close()
