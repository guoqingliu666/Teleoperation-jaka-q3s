"""HTTPS/WebSocket 输入转发，只发送到本机 Quest 输入端口，不加载机器人 SDK。"""
import argparse
import json
from pathlib import Path
import socket
import ssl
import time
from aiohttp import web


def application(port=5006, hand_port=5008):
    app=web.Application(client_max_size=8192)
    app['active']=None
    udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    async def cleanup(application):udp.close()
    app.on_cleanup.append(cleanup)
    async def index(request):return web.FileResponse(Path(__file__).with_name('index.html'))
    async def input_view(request):return web.FileResponse(Path(__file__).with_name('input-view.js'))
    async def receive(request):
        if app['active'] is not None:return web.Response(status=409,text='已有手柄连接')
        ws=web.WebSocketResponse(max_msg_size=8192,heartbeat=2)
        # 先占位再 await，避免两个并发握手都通过上面的独占检查。
        app['active']=ws
        # 网页刷新会把 sequence 和网页时钟归零。由本机转发服务标记本次
        # 连接，两路接收端才能区分“新网页”和“旧数据重放”。客户端无权指定。
        input_session = time.monotonic_ns()
        try:
            await ws.prepare(request)
            async for message in ws:
                if message.type!=web.WSMsgType.TEXT:break
                packet=json.loads(message.data)
                if not isinstance(packet,dict) or packet.get('source')!='quest-webxr':break
                # 操作字段原样保留。连接标识和本机接收时刻只能由此服务
                # 生成，先移除客户端同名字段，防止假冒旧/新连接或刷新时效。
                packet.pop('_quest_relay', None)
                packet.pop('_hand_relay', None)
                relay = dict(session=input_session, received_monotonic=time.monotonic())
                arm_packet = dict(packet, _quest_relay=relay)
                udp.sendto(json.dumps(arm_packet).encode('utf8'),('127.0.0.1',port))
                # 独立的手指通道保留自己的元数据字段；Qt 排队的旧包不能
                # 被误认为刚到的新指令，两路观察到的是同一份原始输入。
                if hand_port is not None:
                    hand_packet = dict(packet, _hand_relay=relay)
                    udp.sendto(json.dumps(hand_packet).encode('utf8'),('127.0.0.1',hand_port))
        except (ValueError,OSError):pass
        finally:
            if app['active'] is ws:app['active']=None
            if ws.prepared:await ws.close()
        return ws
    app.router.add_get('/',index);app.router.add_get('/input-view.js',input_view);app.router.add_get('/input',receive)
    return app


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--cert',required=True);p.add_argument('--key',required=True)
    p.add_argument('--port',type=int,default=8443);p.add_argument('--udp-port',type=int,default=5006)
    a=p.parse_args();tls=ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER);tls.load_cert_chain(a.cert,a.key)
    web.run_app(application(a.udp_port),host='0.0.0.0',port=a.port,ssl_context=tls)
