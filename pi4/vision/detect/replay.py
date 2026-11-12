"""离线回放：读视频/图片序列，逐帧显示

用法：
    python replay.py C:\\camdata\\w1_30s.avi
    python replay.py vision\\data\\some.png

按 ESC 退出；按空格暂停/继续。
"""
import sys

import cv2


def main():
    if len(sys.argv) < 2:
        raise SystemExit("usage: python replay.py <video|image>")
    src = sys.argv[1]
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit("cannot open " + src)
    print("fps", cap.get(cv2.CAP_PROP_FPS),
          "size", cap.get(cv2.CAP_PROP_FRAME_WIDTH), "x",
          cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    paused = False
    while True:
        if not paused:
            ok, frame = cap.read()
            if not ok:
                break
        cv2.imshow("replay  ESC=quit  SPACE=pause", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == 27:
            break
        if key == 32:
            paused = not paused
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
