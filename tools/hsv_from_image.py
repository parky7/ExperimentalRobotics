#!/usr/bin/env python3
"""Suggests hsv_low and hsv_high for image_converter from a picture of the box.

Use a screenshot of image_converter's "rbg" window, or any camera frame, with the box face in view:

    python3 tools/hsv_from_image.py screenshot.png

Drag a rectangle inside the coloured face (not its border or the background) and press Enter. The script prints the
range to pass to image_converter, and shows which pixels of the whole picture that range matches. It also saves that
view next to the picture as <name>_mask.png. The box face should be white and everything else black. Press any key in
the preview window to close it.

Without a display, give the rectangle in pixels instead: --roi X Y WIDTH HEIGHT.
"""
from __future__ import annotations

import argparse
import sys

import cv2
import numpy as np

HUE_MARGIN = 5  # OpenCV hue units (0-180).
SAT_MARGIN = 40
VAL_MARGIN = 40  # Shadows on the face are darker than the patch you select.


def suggest(hsv_patch):
    """hsv_low, hsv_high and a warning (or None) for the pixels of an HSV patch."""
    h, s, v = (hsv_patch[..., i].ravel().astype(int) for i in range(3))
    warning = None
    # Red sits at both ends of the hue scale, which one image_converter range cannot cover.
    if np.mean(h < 15) > 0.1 and np.mean(h > 165) > 0.1:
        warning = ('The colour straddles red (hue near both 0 and 180). image_converter takes one hue range, so it '
                   'will see only part of the face. It needs a code change to accept a range that wraps.')
    if np.median(s) < 50:
        warning = ('The face is nearly grey (low saturation), so walls and floor will likely match too. A box with a '
                   'stronger colour works better.')
    low = [
        max(0, int(np.percentile(h, 2)) - HUE_MARGIN),
        max(0, int(np.percentile(s, 2)) - SAT_MARGIN),
        max(0, int(np.percentile(v, 2)) - VAL_MARGIN),
    ]
    high = [
        min(180, int(np.percentile(h, 98)) + HUE_MARGIN),
        255,
        min(255, int(np.percentile(v, 98)) + VAL_MARGIN),
    ]
    return low, high, warning


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('image', help='Screenshot or camera frame showing the box face.')
    parser.add_argument('--roi', type=int, nargs=4, metavar=('X', 'Y', 'W', 'H'),
                        help='Rectangle inside the box face, in pixels. Skips the selection window.')
    parser.add_argument('--no-preview', action='store_true', help='Do not show the match preview.')
    args = parser.parse_args()

    image = cv2.imread(args.image, cv2.IMREAD_COLOR)
    if image is None:
        sys.exit(f'Could not read {args.image}.')
    if args.roi:
        x, y, w, h = args.roi
    else:
        x, y, w, h = cv2.selectROI('Drag inside the box face, then press Enter', image, showCrosshair=False)
        cv2.destroyAllWindows()
    if w <= 0 or h <= 0:
        sys.exit('No rectangle selected.')

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    low, high, warning = suggest(hsv[y:y + h, x:x + w])
    mask = cv2.inRange(hsv, np.array(low), np.array(high))
    inside = np.mean(mask[y:y + h, x:x + w] > 0)
    mask_path = args.image.rsplit('.', 1)[0] + '_mask.png'
    cv2.imwrite(mask_path, mask)

    print(f'Selected {w} x {h} px at ({x}, {y}).')
    print(f'hsv_low:  {low}')
    print(f'hsv_high: {high}')
    print(f'Matches {inside:.0%} of the selected patch and {np.mean(mask > 0):.0%} of the whole picture.')
    print(f'Matched pixels saved to {mask_path}. Only the box face should be white. If other things are, raise the '
          'saturation minimum (second number of hsv_low) or narrow the hue range (first numbers).')
    if warning:
        print('Warning: ' + warning)
    print('\nStart image_converter with (set box_width and box_height to the face size in metres):')
    print(f'ros2 run image_converter_pkg image_converter --ros-args \\\n'
          f'  -p hsv_low:="[{low[0]}, {low[1]}, {low[2]}]" -p hsv_high:="[{high[0]}, {high[1]}, {high[2]}]" \\\n'
          f'  -p box_width:=0.415 -p box_height:=0.33')

    if not args.no_preview:
        cv2.imshow('Matched pixels (white). Any key closes.', mask)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
