"""Hosted SAM 3 segmentation and VLM pick selection through Roboflow's SDK."""

import json
import os

import cv2
import numpy as np


class RoboflowModels:
    def __init__(self):
        from inference_sdk import InferenceHTTPClient
        self.workspace = os.environ['ROBOFLOW_WORKSPACE']
        self.segment_workflow = os.environ['ROBOFLOW_SEGMENT_WORKFLOW']
        self.select_workflow = os.environ['ROBOFLOW_SELECT_WORKFLOW']
        self.client = InferenceHTTPClient(
            api_url=os.environ.get('ROBOFLOW_API_URL', 'https://serverless.roboflow.com'),
            api_key=os.environ['ROBOFLOW_API_KEY'],
        )

    def segment(self, image):
        result = self.client.run_workflow(
            workspace_name=self.workspace, workflow_id=self.segment_workflow,
            images={'image': image}, use_cache=False,
        )
        predictions = result[0]['predictions']['predictions']
        masks = []
        for prediction in predictions:
            if prediction.get('confidence', 0) < 0.4:
                continue
            points = np.array([[p['x'], p['y']] for p in prediction['points']], dtype=np.int32)
            mask = np.zeros(image.shape[:2], dtype=np.uint8)
            cv2.fillPoly(mask, [points], 1)
            masks.append(mask.astype(bool))
        return masks

    def select(self, annotated_image, candidates):
        ids = [c.name for c in candidates]
        prompt = (
            'Select the next carton for a vacuum top pick. The image labels identify cartons. '
            'Choose only from these geometrically validated candidates: '
            + json.dumps([{'id': c.name, 'center_m': c.center, 'top_m': c.top} for c in candidates])
            + '. Consider occlusion and interference. Return only JSON with selected_id and reason.'
        )
        result = self.client.run_workflow(
            workspace_name=self.workspace, workflow_id=self.select_workflow,
            images={'image': annotated_image}, parameters={'prompt': prompt}, use_cache=False,
        )
        decision = result[0]['decision']
        if isinstance(decision, str):
            decision = json.loads(decision)
        if decision.get('selected_id') not in ids:
            raise ValueError('VLM chose an unknown or inaccessible carton.')
        return decision
