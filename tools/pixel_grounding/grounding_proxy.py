# SPDX-License-Identifier: MulanPSL-2.0
"""Loopback deployment adapter: preserve VLM identity, ground configured pixels."""
import base64,json,time,uuid,threading
from pathlib import Path
import cv2,numpy as np,requests,yaml
from starlette.applications import Starlette
from starlette.requests import Request
from starlette.routing import Route
from starlette.responses import JSONResponse
from .pixel_grounding import described_object,select_profile,refine

ROOT=Path(__file__).resolve().parents[2]
import os
CONFIG_PATH=Path(os.environ.get('PIPER_GROUNDING_CONFIG', str(ROOT/'config/manipulation/pixel_grounding.local.yaml')))
CONFIG=yaml.safe_load(CONFIG_PATH.read_text()) if CONFIG_PATH.is_file() else None
if CONFIG is None:
    raise RuntimeError('Configure PIPER_GROUNDING_CONFIG before starting the optional adapter')
AUDIT_LOCK=threading.Lock()


def parse_reply(content):
    if isinstance(content,list):content=''.join(x.get('text','') for x in content if isinstance(x,dict))
    text=content.strip()
    if text.startswith('```'):text=text.split('\n',1)[1].rsplit('```',1)[0]
    return json.loads(text)


def image_from_request(payload):
    images=[]
    for message in payload.get('messages',[]):
        content=message.get('content',[])
        if not isinstance(content,list):continue
        for item in content:
            if item.get('type')=='image_url':images.append(item['image_url']['url'])
    if len(images)!=1 or not images[0].startswith('data:image/') or ';base64,' not in images[0]:
        raise ValueError('Exactly one inline image required')
    image=cv2.imdecode(np.frombuffer(base64.b64decode(images[0].split(';base64,',1)[1],validate=True),np.uint8),cv2.IMREAD_COLOR)
    if image is None or [image.shape[1],image.shape[0]]!=CONFIG['expected_image_size']:
        raise ValueError('Image size differs from configured pixel calibration')
    return image


def health(request):return JSONResponse(dict(ok=True,adapter='commonSkill-pixel-grounding',profiles=list(CONFIG['profiles'])))


async def completion(request:Request):
    import asyncio
    payload=await request.json()
    if payload.get('stream'):return JSONResponse({'error':'Streaming not supported on detector adapter'},status_code=400)
    # Identity/credentials stay in the authorized original request. No header,
    # credential, or raw request body is recorded by the diagnostic writer.
    return await asyncio.to_thread(forward,payload,request.headers.get('authorization',''))


def forward(payload,authorization):
    endpoint=CONFIG['upstream_base_url'].rstrip('/')+'/chat/completions'
    try:
        response=requests.post(endpoint,headers={'Authorization':authorization},json=payload,timeout=CONFIG['request_timeout_s'])
        if response.status_code!=200:return JSONResponse({'error':'Upstream detector request failed'},status_code=response.status_code)
        body=response.json();selected=select_profile(described_object(payload),CONFIG['profiles'])
        if selected is None:return JSONResponse(body)
        image=image_from_request(payload);raw=parse_reply(body['choices'][0]['message']['content'])
        result,evidence=refine(image,raw,selected[1])
        with AUDIT_LOCK:
            directory=Path(CONFIG['audit_dir']);directory=directory if directory.is_absolute() else ROOT/directory;directory.mkdir(parents=True,exist_ok=True)
            name=f'{time.time_ns()}-{uuid.uuid4().hex[:6]}'
            cv2.imwrite(str(directory/(name+'.jpg')),image)
            (directory/(name+'.json')).write_text(json.dumps(dict(profile=selected[0],raw_detection=raw,grounded_detection=result,evidence=evidence),ensure_ascii=False,indent=2))
            for old in sorted(directory.glob('*.json'))[:-100]:
                old.unlink(missing_ok=True);old.with_suffix('.jpg').unlink(missing_ok=True)
        body['choices'][0]['message']['content']=json.dumps(result,ensure_ascii=False)
        return JSONResponse(body)
    except Exception as exc:
        # Never echo upstream credentials, payload, proxy URLs or exceptions.
        return JSONResponse({'error':'Pixel grounding unavailable','type':type(exc).__name__},status_code=502)

app=Starlette(routes=[Route("/health",health,methods=["GET"]),Route("/v1/chat/completions",completion,methods=["POST"])])
