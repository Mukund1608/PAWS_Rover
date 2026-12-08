"""CPU SegFormer adapter that supplies free-space probabilities."""
import numpy as np
from PIL import Image

# ADE20K floor, road, grass, sidewalk, earth, rug and path.
GROUND_CLASSES = (3, 6, 9, 11, 13, 28, 52)
RGB_MEAN = np.array((.485, .456, .406), dtype=np.float32)
RGB_STD = np.array((.229, .224, .225), dtype=np.float32)


class FreeSpaceModel:
    def __init__(self, filename):
        import onnxruntime as ort

        settings = ort.SessionOptions()
        settings.intra_op_num_threads = 2
        settings.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(filename), sess_options=settings,
                                            providers=['CPUExecutionProvider'])
        self.input_name = self.session.get_inputs()[0].name

    def predict(self, jpeg):
        image = Image.open(jpeg).convert('RGB')
        rgb = np.asarray(image.resize((512, 512), Image.Resampling.BILINEAR), dtype=np.float32) / 255
        tensor = np.ascontiguousarray(((rgb - RGB_MEAN) / RGB_STD).transpose(2, 0, 1)[None])
        logits = self.session.run(None, {self.input_name: tensor})[0]
        if logits.ndim != 4 or logits.shape[:2] != (1, 150):
            raise ValueError('Expected ADE20K SegFormer output with 150 class logits')
        logits = logits[0]
        valid = np.isfinite(logits).all(axis=0)
        logits = np.where(valid, logits, 0.)
        weights = np.exp(logits - logits.max(axis=0))
        ground = weights[list(GROUND_CLASSES)].sum(axis=0) / weights.sum(axis=0)
        ground[~valid] = np.nan
        return np.asarray(Image.fromarray(ground.astype(np.float32)).resize(image.size, Image.Resampling.BILINEAR))
