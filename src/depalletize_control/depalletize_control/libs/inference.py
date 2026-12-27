"""Optional hosted inference. Only the source RGB crop leaves the workcell."""

import base64
import io
import json
import os
from urllib.request import Request, urlopen

import cv2
import numpy as np


def post(service, path, payload):
    url = os.environ[f'{service}_URL'].rstrip('/')
    if not url.startswith(('https://', 'http://127.0.0.1:', 'http://localhost:')):
        raise ValueError('Use HTTPS for remote inference.')
    headers = {'Content-Type': 'application/json'}
    if url.startswith('https://'):
        headers['Authorization'] = 'Bearer ' + os.environ[f'{service}_TOKEN']
    request = Request(url + path, data=json.dumps(payload).encode(), headers=headers)
    with urlopen(request, timeout=90) as response:
        return json.load(response)


def png(image):
    return base64.b64encode(cv2.imencode('.png', image)[1]).decode('ascii')


def segment(image, threshold):
    if not 0 <= threshold <= 1:
        raise ValueError('SAM 3 confidence must be between 0 and 1.')
    result = post('SAM3', '/infer', {'img': png(image), 'threshold': threshold})
    with np.load(io.BytesIO(base64.b64decode(result['npz'])), allow_pickle=False) as data:
        masks, scores = data['masks'], data['scores']
    # Transformers skips resizing when no instances pass the threshold.
    if scores.shape == (0,) and masks.ndim == 3 and masks.shape[0] == 0:
        return []
    if scores.ndim != 1 or masks.shape != (len(scores), *image.shape[:2]):
        raise ValueError('SAM 3 masks must match the source crop and score count.')
    return [masks[i].astype(bool) for i in np.argsort(-scores) if scores[i] >= threshold]


def select(image, candidates):
    options = {c.name: {'height_mm': round(c.top * 1000), 'clearance_mm': round(c.clearance * 1000)}
               for c in candidates}
    prompt = ('Select one carton on the highest layer for vertical suction. Red numbers are IDs. '
              'Compare the visible obstacles and open space around the eligible cartons. '
              'Prefer an unobstructed approach and more clearance. Eligible IDs: ' + json.dumps(options)
              + '. Give the selected ID and a short visual reason.')
    schema = {'type': 'object', 'additionalProperties': False,
              'properties': {'selected_id': {'type': 'string', 'enum': list(options)},
                             'reason': {'type': 'string'}},
              'required': ['selected_id', 'reason']}
    content = [{'type': 'image_url', 'image_url': {'url': 'data:image/png;base64,' + png(image)}},
               {'type': 'text', 'text': prompt}]
    result = post('QWEN', '/v1/chat/completions', {
        'model': 'Qwen/Qwen3-VL-8B-Instruct-FP8', 'temperature': 0, 'max_tokens': 120,
        'messages': [{'role': 'user', 'content': content}],
        'response_format': {'type': 'json_schema', 'json_schema': {'name': 'pick', 'schema': schema}},
    })
    decision = json.loads(result['choices'][0]['message']['content'])
    if decision['selected_id'] not in options or not isinstance(decision['reason'], str):
        raise ValueError('Invalid VLM selection; no pick authorized.')
    return decision
