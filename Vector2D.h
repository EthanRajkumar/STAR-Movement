#pragma once

// Represents a two-dimensional vector in space
class Vector2D {
public:
  float x, y;

  inline Vector2D(float in_x = 0.0f, float in_y = 0.0f) {
    x = in_x;
    y = in_y;
  }

  inline Vector2D add(Vector2D vector) {
    return Vector2D(x + vector.x, y + vector.y);
  }

  inline Vector2D subtract(Vector2D vector) {
    return Vector2D(x - vector.x, y - vector.y);
  }

  inline Vector2D multiply(float scalar) {
    return Vector2D(x * scalar, y * scalar);
  }

  inline Vector2D divide(float scalar) {
    if (scalar == 0.0f)
      return Vector2D(x, y);

    scalar = 1.0f / scalar;
    return Vector2D(x * scalar, y * scalar);
  }

  inline float dot(Vector2D vector) {
    return (x * vector.x) + (y * vector.y);
  }

  inline float cross(Vector2D vector) {
    return (vector.y * x) - (vector.x * y);
  }

  inline Vector2D normalize() {
    Vector2D r(x, y);
    float denominator = sqrtf((x * x) + (y * y));

    if (denominator == 0.0f) {
      r.x = 0.0f;
      r.y = 1.0f;
      return r;
    }

    return r.divide(denominator);
  }

  inline float magnitude() {
    return sqrtf((x * x) + (y * y));
  }
};

// Represents a three-dimensional vector in space
class Vector3D {
public:
  float x, y, z;

  inline Vector3D() {
    x = y = z = 0.0f;
  }

  inline Vector3D(float in_x, float in_y, float in_z) {
    x = in_x;
    y = in_y;
    z = in_z;
  }

  inline Vector3D add(Vector3D vector) {
    return Vector3D(x + vector.x, y + vector.y, z + vector.z);
  }

  inline Vector3D subtract(Vector3D vector) {
    return Vector3D(x - vector.x, y - vector.y, z - vector.z);
  }

  inline Vector3D multiply(float scalar) {
    return Vector3D(x * scalar, y * scalar, z * scalar);
  }

  inline Vector3D divide(float scalar) {
    if (scalar == 0.0f)
      return Vector3D(x, y, z);

    scalar = 1.0f / scalar;
    return Vector3D(x * scalar, y * scalar, z * scalar);
  }

  inline float dot(Vector3D vector) {
    return (x * vector.x) + (y * vector.y) + (z * vector.z);
  }

  inline Vector3D cross(Vector3D vector) {
    float newX = (y * vector.z) - (z * vector.y);
    float newY = (z * vector.x) - (x * vector.z);
    float newZ = (x * vector.y) - (y * vector.x);

    return Vector3D(newX, newY, newZ);
  }

  inline float magnitude() {
    return sqrtf((x * x) + (y * y) + (z * z));
  }

  inline Vector3D normalize() {
    Vector3D r(x, y, z);
    float denominator = magnitude();

    if (denominator == 0.0f) {
      r.x = 0.0f;
      r.y = 0.0f;
      r.z = 1.0f;
      return r;
    }

    return r.divide(denominator);
  }

  inline Vector2D project(Vector3D axisX, Vector3D axisY) {
    return Vector2D(dot(axisX), dot(axisY));
  }

  inline Vector3D rotate(Vector3D k, float theta) {
    Vector3D v(x, y, z);

    float c = cosf(theta);
    float s = sinf(theta);

    Vector3D term1 = v.multiply(c);
    Vector3D term2 = k.cross(v).multiply(s);
    Vector3D term3 = k.multiply(k.dot(v) * (1.0f - c));

    return term1.add(term2).add(term3);
  }
};
