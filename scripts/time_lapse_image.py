import cv2 as cv
import numpy as np

def main():

  vid = cv.VideoCapture("/home/jake/Videos/quad_geom_control/GOPR0283.MP4")

  x_min = 1400
  x_max = 2300
  y_min = 400
  y_max = 1300

  empty_frame_num = 267*24

  frame_nums = [1628, 1644, 1648, 1653, 1658, 1663, 1668, 1672, 1698]

  vid.set(cv.CAP_PROP_POS_FRAMES, empty_frame_num)

  ret, empty_frame = vid.read()
  empty_frame = empty_frame[y_min:y_max, x_min:x_max]
  # cv.imshow("frame", empty_frame)

  draw_frame = empty_frame.copy()

  for frame_num in frame_nums:
    vid.set(cv.CAP_PROP_POS_FRAMES, frame_num)
    ret, frame = vid.read()
    frame = frame[y_min:y_max, x_min:x_max]

    diff = cv.absdiff(cv.cvtColor(frame, cv.COLOR_BGR2GRAY), cv.cvtColor(empty_frame, cv.COLOR_BGR2GRAY))
    kernel = np.ones((5, 5), np.uint8)
    diff = cv.erode(diff, kernel, iterations=1)
    diff = cv.dilate(diff, kernel, iterations=5)

    ret, thresh = cv.threshold(diff, 5, 255, cv.THRESH_BINARY)
    thresh = cv.dilate(thresh, kernel, iterations=3)

    cnts, _ = cv.findContours(thresh.copy(), cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    max_cnt = max(cnts, key=cv.contourArea)

    mask = np.zeros(frame.shape[:2]) # Create mask where white is what we want, black otherwise
    cv.drawContours(mask, [max_cnt], 0, 255, -1)

    draw_frame[mask == 255] = frame[mask == 255]


  cv.imshow("res", draw_frame)

  cv.imwrite('/home/jake/Pictures/quad_geom_ctrl/flip_timelapse.png', draw_frame)

  cv.waitKey()
  cv.destroyAllWindows()


if __name__=="__main__":
  main()