"""Write RGB frames straight into an H.264 MP4 through ffmpeg (no PNG sequence on disk)."""
import subprocess


class Mp4Writer:
    def __init__(self, path, width, height, fps, crf=18):
        self.p = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
                                   "-r", str(fps), "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", str(crf),
                                   "-pix_fmt", "yuv420p", path], stdin=subprocess.PIPE)
        self.n = 0

    def write(self, rgb):
        self.p.stdin.write(rgb.tobytes())
        self.n += 1

    def close(self):
        self.p.stdin.close()
        rc = self.p.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg exited with {rc}")
        return self.n
