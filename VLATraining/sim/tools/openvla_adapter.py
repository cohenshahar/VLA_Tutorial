"""
tools/openvla_adapter.py  —  Phase 11
═══════════════════════════════════════════════════════════════════════════════
OpenVLAAdapter: loads openvla-7b with 4-bit quantization and converts
image + language instruction into joint commands and EM state.

Output format (identical to OctoAdapter):
  "joint_positions" : list[float]  — 6 absolute joint positions (rad), clipped
  "em_command"      : bool         — True → activate EM; False → deactivate
"""

import numpy as np
from PIL import Image

_JOINT_LIMIT    = 2.8
_GRIPPER_THRESH = 0.5
_MODEL_ID       = "openvla/openvla-7b"


class OpenVLAAdapter:
    def __init__(self):
        self._qpos     = np.zeros(6, dtype=np.float64)
        self._model    = None
        self._processor = None

    def load(self):
        from transformers import AutoModelForVision2Seq, AutoProcessor
        import torch

        print("[OpenVLA] Loading model in float16 ...")
        self._processor = AutoProcessor.from_pretrained(
            _MODEL_ID, trust_remote_code=True
        )
        self._model = AutoModelForVision2Seq.from_pretrained(
            _MODEL_ID,
            torch_dtype=torch.float16,
            low_cpu_mem_usage=True,
            device_map="cuda",
            trust_remote_code=True,
        )
        self._model.eval()
        print("[OpenVLA] Model loaded ✅")

    def set_current_pos(self, positions) -> None:
        self._qpos = np.array(positions, dtype=np.float64)

    def reset(self) -> None:
        self._qpos = np.zeros(6, dtype=np.float64)

    def predict(self, image_rgb: np.ndarray, instruction: str) -> dict:
        """
        Parameters
        ----------
        image_rgb   : np.ndarray (H, W, 3) uint8
        instruction : str — language instruction from TaskTreeManager

        Returns
        -------
        dict with "joint_positions" (list[float]) and "em_command" (bool)
        """
        if self._model is None:
            self.load()

        import torch

        image = Image.fromarray(image_rgb)
        prompt = f"In: What action should the robot take to {instruction}?\nOut:"

        inputs = self._processor(prompt, image).to("cuda:0", dtype=torch.float16)

        with torch.no_grad():
            action = self._model.predict_action(
                **inputs, unnorm_key="bridge_orig", do_sample=False
            )

        action = np.asarray(action, dtype=np.float64).flatten()

        # Scale deltas
        action[:6] = action[:6] * 0.05

        # Accumulate and clip
        self._qpos = np.clip(self._qpos + action[:6], -_JOINT_LIMIT, _JOINT_LIMIT)
        gripper    = float(action[6]) if len(action) > 6 else 0.0

        return {
            "joint_positions": self._qpos.tolist(),
            "em_command":      gripper > _GRIPPER_THRESH,
        }