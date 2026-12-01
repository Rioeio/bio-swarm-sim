from pathlib import Path
import numpy as np
from PIL import Image


class FrameRecorder:
    def __init__(self, path: str | Path, fps: int = 30) -> None:
        self.path = Path(path)
        self.fps = max(1, int(fps))
        self._frames: list[np.ndarray] = []

    def __len__(self) -> int:
        return len(self._frames)

    def add_frame(self, frame: np.ndarray) -> None:
        arr = np.asarray(frame, dtype=np.uint8)
        if arr.ndim != 3 or arr.shape[2] != 3:
            raise ValueError(f"Expected RGB frame of shape (H, W, 3), got {arr.shape}")
        self._frames.append(arr.copy())

    def save(self) -> Path:
        if not self._frames:
            raise RuntimeError("No frames recorded; cannot export empty animation")

        self.path.parent.mkdir(parents=True, exist_ok=True)
        ext = self.path.suffix.lower()

        if ext == ".gif":
            images = [Image.fromarray(f, mode="RGB") for f in self._frames]
            duration_ms = max(1, int(round(1000.0 / self.fps)))
            images[0].save(
                self.path,
                save_all=True,
                append_images=images[1:],
                duration=duration_ms,
                loop=0,
                optimize=False,
            )
            return self.path

        if ext == ".mp4":
            try:
                import imageio.v2 as imageio
            except ImportError as exc:
                raise RuntimeError(
                    "MP4 export requires imageio (and ffmpeg); use .gif or install imageio[ffmpeg]"
                ) from exc
            with imageio.get_writer(self.path, fps=self.fps) as writer:
                for frame in self._frames:
                    writer.append_data(frame)
            return self.path

        raise ValueError(f"Unsupported export format '{ext}'; expected .gif or .mp4")

    def __enter__(self) -> "FrameRecorder":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if exc_type is None and self._frames:
            self.save()
