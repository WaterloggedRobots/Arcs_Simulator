"""What the tracking scripts draw into the picture."""
import cv2

RED, GREEN, GREY = (0, 0, 255), (0, 220, 0), (150, 150, 150)


def text(img, s, y, size=0.6):
    """A line in the middle: the camera pane cuts off the picture's sides."""
    k = max(0.5, img.shape[0] / 720.0)
    (w, _), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, size * k * 1.3, 1)
    at = (max(4, (img.shape[1] - w) // 2), int(y))
    cv2.putText(img, s, at, cv2.FONT_HERSHEY_SIMPLEX, size * k * 1.3, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(img, s, at, cv2.FONT_HERSHEY_SIMPLEX, size * k * 1.3, (255, 255, 255), 1, cv2.LINE_AA)


def box(img, b, colour, label="", cross=False):
    x, y, w, h = b
    cv2.rectangle(img, (int(x), int(y)), (int(x + w), int(y + h)), colour, 3 if cross else 2)
    if label:
        cv2.putText(img, label, (int(x), max(14, int(y) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colour, 2, cv2.LINE_AA)
    if cross:
        cv2.drawMarker(img, (int(x + w / 2), int(y + h / 2)), colour, cv2.MARKER_CROSS, 18, 2)


def status(img, s, device):
    h = img.shape[0]
    text(img, s, 0.04 * h + 6)
    if device:
        text(img, device, h - 0.02 * h - 4, 0.45)
