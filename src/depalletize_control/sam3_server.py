"""Standalone SAM 3 service for the inference machine, not a ROS node."""

import base64
import io

from fastapi import FastAPI
import numpy as np
from PIL import Image
from pydantic import BaseModel, Field
import torch
from transformers import Sam3Model, Sam3Processor

app = FastAPI()
device = 'cuda' if torch.cuda.is_available() else 'cpu'
revision = '3c879f39826c281e95690f02c7821c4de09afae7'
processor = Sam3Processor.from_pretrained('facebook/sam3', revision=revision)
model = Sam3Model.from_pretrained('facebook/sam3', revision=revision).to(device).eval()


class Frame(BaseModel):
    img: str
    threshold: float = Field(default=0.70, ge=0, le=1)


@app.get('/health')
def health():
    return {'ready': True}


@app.post('/infer')
def infer(frame: Frame):
    image = Image.open(io.BytesIO(base64.b64decode(frame.img))).convert('RGB')
    inputs = processor(images=image, text='carton box', return_tensors='pt').to(device)
    with torch.inference_mode():
        output = model(**inputs)
    result = processor.post_process_instance_segmentation(
        output, threshold=frame.threshold, mask_threshold=0.5,
        target_sizes=[(image.height, image.width)])[0]
    buffer = io.BytesIO()
    np.savez_compressed(buffer, masks=result['masks'].cpu().numpy().astype(bool),
                        scores=result['scores'].cpu().numpy())
    return {'npz': base64.b64encode(buffer.getvalue()).decode('ascii')}
