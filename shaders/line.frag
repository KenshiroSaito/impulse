#version 410 core

in vec3 line_color; // linear

out vec4 color;

void main() {
    color = vec4(pow(line_color, vec3(1.0 / 2.2)), 1.0);
}
