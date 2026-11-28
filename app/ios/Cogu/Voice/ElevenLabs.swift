// The cloud voice (ADR-004, item 4): ElevenLabs text to speech "with timestamps", the same model and voice as
// sim/brain/eleven.py (eleven_flash_v2_5, Portuguese). The answer carries the audio and, for every character, when
// it is said, which is what moves the face's lips. The key is the user's, read from the Keychain (KeyStore) at the
// moment of the call and sent only in the xi-api-key header; it is never logged or put in a URL.

import Foundation
import Security

struct ElevenLabsTTS: Sendable {
    static let base = URL(string: "https://api.elevenlabs.io")!
    static let model = "eleven_flash_v2_5"
    static let defaultVoice = "OB6x7EbXYlhG4DDTB1XU"   // the Cogu's voice (build/elevenlabs/agent.json); not a secret

    var voiceId: String
    var language = "pt"

    struct Failure: LocalizedError {
        var status: Int
        var detail: String
        var errorDescription: String? {
            switch status {
            case 401: "A ElevenLabs recusou a chave (401)."
            case 402, 429: "A ElevenLabs recusou agora (\(status)): créditos ou limite."
            default: "A ElevenLabs respondeu \(status). \(detail)"
            }
        }
    }

    /// The MP3 and its alignment (nil if the answer had none).
    func speech(_ text: String, key: String) async throws -> (audio: Data, alignment: Alignment?) {
        var url = Self.base.appending(path: "v1/text-to-speech/\(voiceId)/with-timestamps")
        url.append(queryItems: [URLQueryItem(name: "output_format", value: "mp3_44100_64")])
        var req = URLRequest(url: url, timeoutInterval: 20)
        req.httpMethod = "POST"
        req.setValue(key, forHTTPHeaderField: "xi-api-key")
        req.setValue("application/json", forHTTPHeaderField: "Content-Type")
        req.httpBody = try JSONSerialization.data(withJSONObject: [
            "text": text, "model_id": Self.model, "language_code": language,
        ])
        let (data, response) = try await URLSession.shared.data(for: req)
        let status = (response as? HTTPURLResponse)?.statusCode ?? 0
        guard (200..<300).contains(status) else {
            throw Failure(status: status, detail: String(decoding: data.prefix(200), as: UTF8.self))
        }
        return try Self.decode(data)
    }

    /// The JSON of /with-timestamps: `audio_base64` and `alignment` {characters, character_start_times_seconds,
    /// character_end_times_seconds} (`normalized_alignment` too, for the normalised text; the original is used).
    static func decode(_ data: Data) throws -> (audio: Data, alignment: Alignment?) {
        struct Raw: Decodable {
            struct A: Decodable {
                var characters: [String]
                var character_start_times_seconds: [Double]
                var character_end_times_seconds: [Double]
            }
            var audio_base64: String
            var alignment: A?
            var normalized_alignment: A?
        }
        let raw = try JSONDecoder().decode(Raw.self, from: data)
        guard let audio = Data(base64Encoded: raw.audio_base64) else {
            throw Failure(status: 200, detail: "áudio inválido")
        }
        let alignment = (raw.alignment ?? raw.normalized_alignment).map {
            Alignment(characters: $0.characters.map { $0.first ?? " " },
                      starts: $0.character_start_times_seconds, ends: $0.character_end_times_seconds)
        }
        return (audio, alignment?.isValid == true ? alignment : nil)
    }
}

/// The ElevenLabs key in the Keychain of this iPhone only (not synced, not in backups), readable after the first
/// unlock so the robot can talk with the screen locked. Entered by the user in the face's settings; never shipped.
enum KeyStore {
    private static let service = "io.github.laroccathebrux.cogu.elevenlabs"
    private static let account = "api-key"

    private static var query: [String: Any] {
        [kSecClass as String: kSecClassGenericPassword,
         kSecAttrService as String: service,
         kSecAttrAccount as String: account]
    }

    static var hasKey: Bool { read() != nil }

    static func read() -> String? {
        var q = query
        q[kSecReturnData as String] = true
        q[kSecMatchLimit as String] = kSecMatchLimitOne
        var out: CFTypeRef?
        guard SecItemCopyMatching(q as CFDictionary, &out) == errSecSuccess, let data = out as? Data,
              let key = String(data: data, encoding: .utf8), !key.isEmpty else { return nil }
        return key
    }

    @discardableResult
    static func save(_ key: String) -> Bool {
        let key = key.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !key.isEmpty else { return false }
        delete()
        var q = query
        q[kSecValueData as String] = Data(key.utf8)
        q[kSecAttrAccessible as String] = kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly
        return SecItemAdd(q as CFDictionary, nil) == errSecSuccess
    }

    static func delete() {
        SecItemDelete(query as CFDictionary)
    }
}
