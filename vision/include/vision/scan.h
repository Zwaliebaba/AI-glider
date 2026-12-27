// Turns a classified picture into distances. Runs on the vision computer, after the neural network
// has marked every part of the picture as sky, ground or obstacle.
//
// One camera sees no distances. But the flight computer knows the height and where the horizon is,
// and an obstacle stands on the ground: the lower its foot is in the picture, the closer it is.
#ifndef VISION_SCAN_H
#define VISION_SCAN_H

#include <stdbool.h>
#include <stdint.h>

#include "flight/obstacles.h"

typedef enum { CLASS_SKY, CLASS_GROUND, CLASS_OBSTACLE } PictureClass;

typedef struct {
    const uint8_t *classes;  // PictureClass, row by row from the top left
    int width, height;
    float half_width, half_height;  // tangent of half the view
} ClassPicture;

// From the flight computer, at the moment the picture was taken.
typedef struct {
    GroundPoint at;
    float height;            // m above the ground
    float roll, pitch, yaw;  // rad
} CameraPose;

void scan_picture(const ClassPicture *picture, const CameraPose *pose, ObstacleScan *scan);

#endif
