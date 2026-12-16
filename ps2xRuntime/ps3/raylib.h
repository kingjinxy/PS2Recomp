// The part of raylib the runtime uses, for the PS3 (RSX framebuffer, libaudio, libio pad). Put this directory
// ahead of raylib on the include path. Implemented in ps3_host.cpp.
#pragma once
#include <cstddef>
#include <cstdint>

struct Color { unsigned char r, g, b, a; };
struct Vector2 { float x, y; };
struct Rectangle { float x, y, width, height; };
struct Image { void *data; int width, height, mipmaps, format; };
struct Texture { unsigned id; int width, height, mipmaps, format; };
typedef Texture Texture2D;
struct AudioStream { void *buffer; void *processor; unsigned sampleRate, sampleSize, channels; };
struct Sound { AudioStream stream; unsigned frameCount; };
struct Wave { unsigned frameCount, sampleRate, sampleSize, channels; void *data; };
typedef void (*AudioCallback)(void *bufferData, unsigned frames);

#define WHITE Color{255, 255, 255, 255}
#define BLACK Color{0, 0, 0, 255}
#define BLANK Color{0, 0, 0, 0}
#define MAGENTA Color{255, 0, 255, 255}
enum { FLAG_WINDOW_RESIZABLE = 4 };
enum KeyboardKey
{
    KEY_NULL = 0, KEY_SPACE, KEY_ENTER, KEY_TAB, KEY_ESCAPE, KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP,
    KEY_LEFT_SHIFT, KEY_RIGHT_SHIFT, KEY_LEFT_CONTROL, KEY_RIGHT_CONTROL, KEY_ONE, KEY_THREE, KEY_F1, KEY_KP_0, KEY_KP_1,
    KEY_A, KEY_C, KEY_D, KEY_E, KEY_Q, KEY_S, KEY_V, KEY_W, KEY_X, KEY_Z
};
enum GamepadButton
{
    GAMEPAD_BUTTON_UNKNOWN = 0, GAMEPAD_BUTTON_LEFT_FACE_UP, GAMEPAD_BUTTON_LEFT_FACE_RIGHT, GAMEPAD_BUTTON_LEFT_FACE_DOWN,
    GAMEPAD_BUTTON_LEFT_FACE_LEFT, GAMEPAD_BUTTON_RIGHT_FACE_UP, GAMEPAD_BUTTON_RIGHT_FACE_RIGHT, GAMEPAD_BUTTON_RIGHT_FACE_DOWN,
    GAMEPAD_BUTTON_RIGHT_FACE_LEFT, GAMEPAD_BUTTON_LEFT_TRIGGER_1, GAMEPAD_BUTTON_LEFT_TRIGGER_2, GAMEPAD_BUTTON_RIGHT_TRIGGER_1,
    GAMEPAD_BUTTON_RIGHT_TRIGGER_2, GAMEPAD_BUTTON_MIDDLE_LEFT, GAMEPAD_BUTTON_MIDDLE, GAMEPAD_BUTTON_MIDDLE_RIGHT,
    GAMEPAD_BUTTON_LEFT_THUMB, GAMEPAD_BUTTON_RIGHT_THUMB
};
enum GamepadAxis { GAMEPAD_AXIS_LEFT_X = 0, GAMEPAD_AXIS_LEFT_Y, GAMEPAD_AXIS_RIGHT_X, GAMEPAD_AXIS_RIGHT_Y, GAMEPAD_AXIS_LEFT_TRIGGER, GAMEPAD_AXIS_RIGHT_TRIGGER };

void SetConfigFlags(unsigned flags);
void InitWindow(int width, int height, const char *title);
void CloseWindow();
bool IsWindowReady();
bool WindowShouldClose();
int GetScreenWidth();
int GetScreenHeight();
void SetTargetFPS(int fps);
void BeginDrawing();
void EndDrawing();
void ClearBackground(Color color);
Image GenImageColor(int width, int height, Color color);
void UnloadImage(Image image);
Texture2D LoadTextureFromImage(Image image);
void UpdateTexture(Texture2D texture, const void *pixels);
void UnloadTexture(Texture2D texture);
void DrawTexturePro(Texture2D texture, Rectangle source, Rectangle dest, Vector2 origin, float rotation, Color tint);

void InitAudioDevice();
void CloseAudioDevice();
bool IsAudioDeviceReady();
AudioStream LoadAudioStream(unsigned sampleRate, unsigned sampleSize, unsigned channels);
bool IsAudioStreamValid(AudioStream stream);
void SetAudioStreamCallback(AudioStream stream, AudioCallback callback);
void PlayAudioStream(AudioStream stream);
void StopAudioStream(AudioStream stream);
void UnloadAudioStream(AudioStream stream);
// One-shot samples (the SPU2 voice path) are not mixed yet: they load, never play, and report finished.
Wave LoadWaveFromMemory(const char *fileType, const unsigned char *fileData, int dataSize);
Sound LoadSoundFromWave(Wave wave);
void UnloadWave(Wave wave);
void UnloadSound(Sound sound);
void PlaySound(Sound sound);
void StopSound(Sound sound);
bool IsSoundPlaying(Sound sound);
void SetSoundPitch(Sound sound, float pitch);
void SetSoundVolume(Sound sound, float volume);

bool IsKeyDown(int key);
bool IsKeyPressed(int key);
bool IsGamepadAvailable(int gamepad);
bool IsGamepadButtonDown(int gamepad, int button);
float GetGamepadAxisMovement(int gamepad, int axis);
