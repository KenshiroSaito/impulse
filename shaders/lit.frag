#version 410 core

// Blinn-Phong shading with one directional light and its shadows. Colors are linear until the last
// line.

in vec3 world_position;
in vec3 world_normal;
in vec3 base_color;

uniform vec3 camera_position;
uniform vec3 to_light; // unit length
uniform vec3 sky_color;
uniform bool is_ground;
uniform sampler2DShadow shadow_map; // at texture unit 0
uniform mat4 shadow_view_projection;
uniform float shadow_texel_size; // metres

out vec4 color;

const float ambient = 0.25;
const float diffuse = 0.75;
const float specular = 0.25;
const float shininess = 48.0;

// Lines every metre, about one pixel wide, fading out where they would be too dense to resolve.
float grid(vec2 position) {
    vec2 pixel = max(fwidth(position), vec2(1e-6));
    vec2 distance_in_pixels = abs(fract(position - 0.5) - 0.5) / pixel;
    float line = 1.0 - min(min(distance_in_pixels.x, distance_in_pixels.y), 1.0);
    return line * (1.0 - smoothstep(0.1, 0.5, max(pixel.x, pixel.y)));
}

// The share of the light that reaches the surface, from 0 to 1. Averages 3 x 3 lookups, so the edges
// of shadows are soft.
float light_share(vec3 normal, float lambert) {
    // The lookups spread over the map, where a sloped surface is nearer to the light than here.
    // Without moving away from the surface, it would cast stripes of shadow on itself.
    float slope = sqrt(1.0 - lambert * lambert);
    vec3 position = world_position + normal * (3.0 * slope * shadow_texel_size);
    vec3 lookup = (shadow_view_projection * vec4(position, 1.0)).xyz * 0.5 + 0.5;
    lookup.z = min(lookup.z, 1.0); // behind everything that casts shadows
    vec2 texel = 1.0 / vec2(textureSize(shadow_map, 0));
    float sum = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            sum += texture(shadow_map, lookup + vec3(vec2(x, y) * texel, 0.0));
        }
    }
    return sum / 9.0;
}

void main() {
    vec3 normal = normalize(world_normal);
    vec3 to_camera = normalize(camera_position - world_position);
    vec3 halfway = normalize(to_light + to_camera);

    float lambert = clamp(dot(normal, to_light), 0.0, 1.0);
    float highlight = lambert > 0.0 ? pow(max(dot(normal, halfway), 0.0), shininess) : 0.0;

    if (lambert > 0.0) {
        float share = light_share(normal, lambert);
        lambert *= share;
        highlight *= share;
    }

    vec3 surface = base_color;
    if (is_ground) {
        surface = mix(surface, surface * 0.4, grid(world_position.xz));
        highlight = 0.0;
    }
    vec3 result = surface * (ambient + diffuse * lambert) + vec3(specular * highlight);

    if (is_ground) {
        // Hides the edge of the ground mesh.
        result = mix(result, sky_color, smoothstep(40.0, 150.0, distance(camera_position, world_position)));
    }
    color = vec4(pow(result, vec3(1.0 / 2.2)), 1.0);
}
