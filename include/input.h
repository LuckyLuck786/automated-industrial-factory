#ifndef FACTORY_INPUT_H
#define FACTORY_INPUT_H

/* Keyboard and mouse state collected from GLFW callbacks, with per-frame
 * edge detection (pressed this frame) for keys and buttons. */

#include <stdbool.h>

#define INPUT_KEY_COUNT 512
#define INPUT_BUTTON_COUNT 8

struct GLFWwindow;

typedef struct {
    bool key_down[INPUT_KEY_COUNT];
    bool key_pressed[INPUT_KEY_COUNT];
    bool button_down[INPUT_BUTTON_COUNT];
    bool button_pressed[INPUT_BUTTON_COUNT];
    bool button_released[INPUT_BUTTON_COUNT];
    double mouse_x, mouse_y;   /* window coordinates (points) */
    double mouse_dx, mouse_dy;
    double scroll;
    bool shift, ctrl;
} InputState;

void input_attach(InputState *in, struct GLFWwindow *window);
void input_begin_frame(InputState *in); /* clear edges; call before glfwPollEvents */

#endif
