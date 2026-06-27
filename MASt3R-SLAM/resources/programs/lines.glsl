#version 330

// Keep this shader aligned with in3d.geometry.LineGeometry.
// The 4th component of in_position_w stores requested thickness, but native
// GL_LINES is more reliable than a geometry-shader thick-line path in Docker.

#if defined VERTEX_SHADER

in vec4 in_position_w;
in vec4 in_color;

uniform mat4 m_model;
uniform mat4 m_camera;
uniform mat4 m_proj;

out vec4 v_color;

void main()
{
    gl_Position = m_proj * m_camera * m_model * vec4(in_position_w.xyz, 1.0);
    v_color = in_color;
}

#elif defined FRAGMENT_SHADER

in vec4 v_color;
out vec4 frag_color;

void main()
{
    frag_color = v_color;
}

#endif
