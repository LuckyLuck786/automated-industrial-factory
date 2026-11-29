/*
 * input.c - GLFW input callbacks feeding an InputState.
 */
#include "input.h"

#include <GLFW/glfw3.h>
#include <string.h>

static InputState *state_of(GLFWwindow *w) { return (InputState *)glfwGetWindowUserPointer(w); }

static void key_cb(GLFWwindow *w, int key, int scancode, int action, int mods)
{
    (void)scancode;
    InputState *in = state_of(w);
    in->shift = (mods & GLFW_MOD_SHIFT) != 0;
    in->ctrl = (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SUPER)) != 0;
    if (key < 0 || key >= INPUT_KEY_COUNT) return;
    if (action == GLFW_PRESS) {
        in->key_down[key] = true;
        in->key_pressed[key] = true;
    } else if (action == GLFW_RELEASE) {
        in->key_down[key] = false;
    } else if (action == GLFW_REPEAT) {
        in->key_pressed[key] = true;
    }
}

static void button_cb(GLFWwindow *w, int button, int action, int mods)
{
    (void)mods;
    InputState *in = state_of(w);
    if (button < 0 || button >= INPUT_BUTTON_COUNT) return;
    if (action == GLFW_PRESS) {
        in->button_down[button] = true;
        in->button_pressed[button] = true;
    } else if (action == GLFW_RELEASE) {
        in->button_down[button] = false;
        in->button_released[button] = true;
    }
}

static void cursor_cb(GLFWwindow *w, double x, double y)
{
    InputState *in = state_of(w);
    in->mouse_dx += x - in->mouse_x;
    in->mouse_dy += y - in->mouse_y;
    in->mouse_x = x;
    in->mouse_y = y;
}

static void scroll_cb(GLFWwindow *w, double dx, double dy)
{
    (void)dx;
    state_of(w)->scroll += dy;
}

void input_attach(InputState *in, GLFWwindow *window)
{
    memset(in, 0, sizeof(*in));
    glfwSetWindowUserPointer(window, in);
    glfwSetKeyCallback(window, key_cb);
    glfwSetMouseButtonCallback(window, button_cb);
    glfwSetCursorPosCallback(window, cursor_cb);
    glfwSetScrollCallback(window, scroll_cb);
    glfwGetCursorPos(window, &in->mouse_x, &in->mouse_y);
}

void input_begin_frame(InputState *in)
{
    memset(in->key_pressed, 0, sizeof(in->key_pressed));
    memset(in->button_pressed, 0, sizeof(in->button_pressed));
    memset(in->button_released, 0, sizeof(in->button_released));
    in->mouse_dx = in->mouse_dy = 0.0;
    in->scroll = 0.0;
}
