#version 410 core

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;

// The same for all vertices of one copy of the mesh.
layout(location = 2) in vec3 instance_position;
layout(location = 3) in vec4 instance_orientation; // a unit quaternion
layout(location = 4) in vec3 instance_scale;
layout(location = 5) in vec3 instance_color; // linear

uniform mat4 view_projection;

out vec3 world_position;
out vec3 world_normal;
out vec3 base_color;

vec3 rotate(vec4 q, vec3 v) {
    vec3 t = 2.0 * cross(q.xyz, v);
    return v + q.w * t + cross(q.xyz, t);
}

void main() {
    world_position = instance_position + rotate(instance_orientation, position * instance_scale);
    // Dividing by the scale keeps the normal perpendicular. The fragment shader normalises it.
    world_normal = rotate(instance_orientation, normal / instance_scale);
    base_color = instance_color;
    gl_Position = view_projection * vec4(world_position, 1.0);
}
