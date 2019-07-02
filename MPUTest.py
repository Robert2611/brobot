# Importing modules/libraries
from OpenGL.GL import *
from OpenGL.GLU import *
import pygame
from pygame.locals import *
from time import sleep
import serial
import math

# Initializing Variabes
roll = pitch = yaw = 0.0

s = serial.Serial('COM5', baudrate=115200)


def resize(width, height):
    if height == 0:
        height = 1
    glViewport(0, 0, width, height)
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    gluPerspective(45, 1.0 * width / height, 0.1, 100.0)
    glMatrixMode(GL_MODELVIEW)
    glLoadIdentity()


def init():
    glShadeModel(GL_SMOOTH)
    glClearColor(0.0, 0.0, 0.0, 0.0)
    glClearDepth(1.0)
    glEnable(GL_DEPTH_TEST)
    glDepthFunc(GL_LEQUAL)
    glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST)

# Funtion to displpitch in GUI


def drawtext(position, textstring):
    font = pygame.font.SysFont("Courier", 18, True)
    textsurface = font.render(
        textstring, True, (255, 255, 255, 255), (0, 0, 0, 255))
    textData = pygame.image.tostring(textsurface, "RGBA", True)
    glRasterPos3d(*position)
    glDrawPixels(textsurface.get_width(), textsurface.get_height(),
                 GL_RGBA, GL_UNSIGNED_BYTE, textData)

# Function to displpitch the block


def draw():
    global roll, pitch, yaw
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

    glLoadIdentity()
    glTranslatef(0, 0.0, -7.0)

    osd_text = "pitch: " + str("{0:.2f}".format(pitch)) + ", roll: " + str(
        "{0:.2f}".format(roll)) + ", yaw: " + str("{0:.2f}".format(yaw))

    drawtext((-2, -2, 2), osd_text)

    # the wpitch I'm holding the IMU board, X and Y rollis are switched,with respect to the OpenGL coordinate system

    glRotatef(yaw + 180, 0.0, 1.0, 0.0)	  # Yaw, rotate around y-rollis

    glRotatef(pitch, 1.0, 0.0, 0.0)		  # Pitch, rotate around x-rollis
    glRotatef(-1 * roll, 0.0, 0.0, 1.0)	 # Roll, rotate around z-rollis

    glBegin(GL_QUADS)
    glColor3f(1.0, 0.5, 0.0)
    glVertex3f(1.0, 0.2, -1.0)
    glVertex3f(-1.0, 0.2, -1.0)
    glVertex3f(-1.0, 0.2, 1.0)
    glVertex3f(1.0, 0.2, 1.0)

    glColor3f(1.0, 0.5, 0.0)
    glVertex3f(1.0, -0.2, 1.0)
    glVertex3f(-1.0, -0.2, 1.0)
    glVertex3f(-1.0, -0.2, -1.0)
    glVertex3f(1.0, -0.2, -1.0)

    glColor3f(1.0, 0.0, 0.0)
    glVertex3f(1.0, 0.2, 1.0)
    glVertex3f(-1.0, 0.2, 1.0)
    glVertex3f(-1.0, -0.2, 1.0)
    glVertex3f(1.0, -0.2, 1.0)

    glColor3f(1.0, 1.0, 0.0)
    glVertex3f(1.0, -0.2, -1.0)
    glVertex3f(-1.0, -0.2, -1.0)
    glVertex3f(-1.0, 0.2, -1.0)
    glVertex3f(1.0, 0.2, -1.0)

    glColor3f(0.0, 0.0, 1.0)
    glVertex3f(-1.0, 0.2, 1.0)
    glVertex3f(-1.0, 0.2, -1.0)
    glVertex3f(-1.0, -0.2, -1.0)
    glVertex3f(-1.0, -0.2, 1.0)

    glColor3f(1.0, 0.0, 1.0)
    glVertex3f(1.0, 0.2, -1.0)
    glVertex3f(1.0, 0.2, 1.0)
    glVertex3f(1.0, -0.2, 1.0)
    glVertex3f(1.0, -0.2, -1.0)
    glEnd()


count = 1


def read():
    s.flush()
    l = ""
    try:
        while not l.startswith(str("YPR")):
            l = s.readline().decode('ascii')
        global yaw, pitch, roll
        [yaw, pitch, roll] = [float(d) for d in l[3:].split(",")]
    except:
        pass


def main():
    global roll, pitch, yaw
    global s
    global count
    video_flags = OPENGL | DOUBLEBUF
    pygame.init()
    screen = pygame.display.set_mode((640, 480), video_flags)
    pygame.display.set_caption("Press Esc to quit")
    resize(640, 480)
    init()
    frames = 0
    ticks = pygame.time.get_ticks()
    while 1:
        event = pygame.event.poll()
        if event.type == QUIT or (event.type == KEYDOWN and event.key == K_ESCAPE):
            break
        pygame.display.flip()
        frames = frames + 1
        count -= 1
        read()
        draw()


if __name__ == '__main__':
    main()
