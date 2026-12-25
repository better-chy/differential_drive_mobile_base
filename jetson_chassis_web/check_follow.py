"""Run only with simulate.py (loopback WebSocket, pseudo-CAN, ROS domain 94)."""
import asyncio, glob, json, sys, time
sys.path.insert(0,glob.glob("vendor/*whl")[0])
from websockets.legacy.client import connect

def link(path):
    return connect("ws://127.0.0.1:18080/"+path,origin="http://127.0.0.1:18080")

async def test():
    async with link('ws') as ws:
        async def until(phase, timeout=40):
            end = time.monotonic()+timeout
            last = ''
            while time.monotonic()<end:
                s=json.loads(await asyncio.wait_for(ws.recv(),2))
                assert s['sim']
                if s['mine']:
                    await send(s,'hold',x=0,y=1,limit=100)
                if s['phase'] != last:
                    print(s['phase'], s['note'], s['tracking'],flush=True)
                    last=s['phase']
                if phase(s):
                    return s
            raise AssertionError(s)
        async def send(s,op,**kw):
            await ws.send(json.dumps(dict(stamp=s['stamp'],op=op,**kw)))
        async def enroll(s):
            assert s['phase']=='preview' and not s['enrollment']['shots']
            await send(s,'follow')
            s=await until(lambda s:s['phase']=='preview' and '正面' in s['note'],2)
            await send(s,'capture',side='front')
            s=await until(lambda s:s['enrollment']['shots'].get('front') or s['enrollment']['error'],4)
            assert not s['enrollment']['error'], s['enrollment']['error']
            assert s['enrollment']['images']['front'].startswith('/9j/')
            await send(s,'follow')
            s=await until(lambda s:s['phase']=='preview' and not s['enrollment']['pending'],2)
            await send(s,'capture',side='back')
            s=await until(lambda s:s['enrollment']['shots'].get('back'),3)
            assert s['enrollment']['images']['back'].startswith('/9j/')
            assert s['v']==s['w']==0
            return s
        s=await until(lambda s:s['ready'] and s['warm'])
        pid=s['worker']
        assert pid and s['phase']=='locked'
        values=dict(speed=1.1,distance=1.35,turn=.25)
        await send(s,'follow',values=values)
        s=await until(lambda s:s['note'] and s['phase']=='locked',3)
        await send(s,'preview',values=dict(values,speed=2))
        s=await until(lambda s:s['phase']=='locked' and '启动失败' in s['note'],3)
        await send(s,'preview',values=values)
        s=await until(lambda s:s['phase']=='preview')
        assert s['v']==s['w']==0 and s['values']==values
        async with link('video') as video:
            await video.send(s['video'])
            kinds=set()
            for _ in range(5):
                buf=await asyncio.wait_for(video.recv(),1)
                assert buf[1:3]==b'\xff\xd8'
                kinds.add(buf[0])
                if len(kinds)==2:break
            assert kinds=={0,1}
            s=await until(lambda s:s['phase']=='preview' and time.monotonic()-s['stamp']<.1)
            s=await enroll(s)
            first=s['enrollment']['shots']['front']
            await send(s,'capture',side='front')
            s=await until(lambda s:s['enrollment']['shots'].get('front') not in (None,first),3)
            assert 'back' not in s['enrollment']['shots']
            await send(s,'capture',side='back')
            s=await until(lambda s:s['enrollment']['shots'].get('back'),3)
            await send(s,'follow')
            s=await until(lambda s:s['phase']=='following' and s['tracking'].get('state')=='LOCKED',12)
        await ws.close()
        await asyncio.sleep(16)
        async with link('ws') as ws:
            s=await until(lambda s:s['phase']=='following',2)
            assert not s['mine'] and 0 <= s['v'] <= 1.1 and abs(s['w'])<=.25
            async with link('video') as video:
                await video.send(s['video'])
                assert { (await asyncio.wait_for(video.recv(),2))[0] for _ in range(4) } == {0,1}
            print("autonomous after 16s disconnect, both streams recovered")
            s=await until(lambda s: time.monotonic()-s['stamp']<.1)
            await send(s,'stop')
            s=await until(lambda s:s['phase']=='locked' and s['warm'],15)
            for speed in (.12,.28):
                assert s['worker']==pid
                settings=dict(speed=speed,distance=1.6,turn=.2)
                await send(s,'preview',values=settings)
                s=await until(lambda s:s['phase']=='preview')
                s=await enroll(s)
                start=time.monotonic()
                await send(s,'follow',values=settings)
                s=await until(lambda s:s['phase']=='following',3)
                print('warm start',time.monotonic()-start,'s, worker',s['worker'])
                assert s['worker']==pid and s['values']==settings
                await send(s,'stop')
                s=await until(lambda s:s['phase']=='locked' and s['warm'],5)
                assert s['v']==s['w']==0
        print('dual JPEG, preview, follow, stop and cleanup passed')
asyncio.run(test())
