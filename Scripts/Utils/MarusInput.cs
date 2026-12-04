// Copyright 2022 Laboratory for Underwater Systems and Technologies (LABUST)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using System;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.Controls;

namespace Marus.Utils
{
    /// <summary>
    /// Input System replacement for the legacy UnityEngine.Input calls used by MARUS.
    /// Returns "not pressed"/zero when no keyboard or mouse exists (headless runs).
    /// </summary>
    public static class MarusInput
    {
        // Legacy Input Manager default sensitivity for "Mouse X"/"Mouse Y".
        const float MouseAxisScale = 0.1f;

        public static bool GetKey(KeyCode key) => Find(key)?.isPressed ?? false;
        public static bool GetKeyDown(KeyCode key) => Find(key)?.wasPressedThisFrame ?? false;
        public static bool anyKeyDown => Keyboard.current?.anyKey.wasPressedThisFrame ?? false;

        public static bool GetMouseButton(int button) => MouseButton(button)?.isPressed ?? false;
        public static bool GetMouseButtonDown(int button) => MouseButton(button)?.wasPressedThisFrame ?? false;
        public static bool GetMouseButtonUp(int button) => MouseButton(button)?.wasReleasedThisFrame ?? false;
        public static Vector3 mousePosition => Mouse.current?.position.ReadValue() ?? Vector2.zero;
        public static Vector2 mouseScrollDelta => Mouse.current?.scroll.ReadValue() ?? Vector2.zero;

        public static float GetAxis(string axis) => GetAxisRaw(axis);

        public static float GetAxisRaw(string axis)
        {
            switch (axis)
            {
                case "Horizontal": return Dir(KeyCode.D, KeyCode.RightArrow) - Dir(KeyCode.A, KeyCode.LeftArrow);
                case "Vertical": return Dir(KeyCode.W, KeyCode.UpArrow) - Dir(KeyCode.S, KeyCode.DownArrow);
                case "Mouse X": return (Mouse.current?.delta.ReadValue().x ?? 0f) * MouseAxisScale;
                case "Mouse Y": return (Mouse.current?.delta.ReadValue().y ?? 0f) * MouseAxisScale;
                default: throw new ArgumentException($"Unknown input axis '{axis}'");
            }
        }

        static float Dir(KeyCode a, KeyCode b) => GetKey(a) || GetKey(b) ? 1f : 0f;

        static ButtonControl MouseButton(int button)
        {
            var mouse = Mouse.current;
            if (mouse == null) return null;
            switch (button)
            {
                case 0: return mouse.leftButton;
                case 1: return mouse.rightButton;
                case 2: return mouse.middleButton;
                default: return null;
            }
        }

        static KeyControl Find(KeyCode code)
        {
            var keyboard = Keyboard.current;
            if (keyboard == null) return null;
            // Letters follow the active layout (QWERTZ etc.) like the legacy KeyCode did.
            if (code >= KeyCode.A && code <= KeyCode.Z)
                return keyboard.FindKeyOnCurrentKeyboardLayout(code.ToString().ToLowerInvariant());
            return Enum.TryParse<Key>(code.ToString(), out var key) ? keyboard[key] : null;
        }
    }
}
