import json, sys, asyncio, glob
sys.path.insert(0,glob.glob("vendor/*whl")[0])
from websockets.legacy.client import connect

def open_sim():
    return connect("ws://127.0.0.1:18080/ws",origin="http://127.0.0.1:18080")
async def recv(ws):
    s=json.loads(await asyncio.wait_for(ws.recv(),1))
    assert s["sim"] is True
    return s
async def send(ws,s,op,**kw):
    await ws.send(json.dumps(dict(stamp=s["stamp"],op=op,**kw)))
async def arm(ws,s):
    await send(ws,s,"arm")
    for i in range(18):
        s=await recv(ws)
        if s['mine']:
            await send(ws,s,"hold",x=0,y=0,limit=25)
            if s['phase']=='active':
                print('confirmed',s);return s
    raise AssertionError(s)
async def test():
    async with open_sim() as ws, open_sim() as second:
        for client in (ws,second):
            s=await recv(client)
            assert s["ready"] and s["phase"]=="locked" and not s["mine"]
        s=await arm(ws,await recv(ws))
        await send(ws,s,'hold',x=0,y=1,limit=25)
        s=await recv(ws)
        assert s['v']==.375,s
        for gear in (50,100):
            await send(ws,s,'hold',x=0,y=1,limit=gear)
            s=await recv(ws)
            assert s['v']==1.5*gear/100,s
        await send(second,await recv(second),'arm')
        await send(ws,s,'hold',x=1,y=0,limit=100)
        s=await recv(ws)
        assert s['mine'] and s['w']<-.35,s
        await send(ws,s,'release')
        s=await recv(ws)
        assert s['v']==s['w']==0
        await send(ws,s,'hold',x=0,y=-1,limit=50)
        s=await recv(ws)
        assert s['v']==-.75,s
        for _ in range(8):s=await recv(ws)
        assert s['phase']=='locked' and s['v']==0 and not s['mine'],s
        print('release, ownership, forward, reverse, turn, timeout passed')
        s=await arm(ws,s)
        await send(ws,s,'stop')
        for i in range(6):s=await recv(ws)
        assert s['phase']=='locked',s
        s=await arm(ws,s)
        await ws.close()
        for i in range(45):
            s=await recv(second)
            if s['phase']=='locked' and '断开' in s['note']:break
        assert s['phase']=='locked' and not s['mine'] and '断开' in s['note'],s
        print('stop and disconnect passed')
asyncio.run(test())
