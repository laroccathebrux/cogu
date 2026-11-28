// The face's settings: the ElevenLabs key (typed here, kept in this iPhone's Keychain, never shipped) and a test of
// the voice. Without a key the Cogu says only his recorded phrases.

import SwiftUI

struct VoiceSettingsSheet: View {
    let voice: CoguVoice
    @State private var keyText = ""
    @State private var phrase = "Oi! Eu sou o Cogu."
    @State private var voiceText = ""
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    if voice.hasKey {
                        Label("Chave guardada neste iPhone", systemImage: "key.fill")
                            .foregroundStyle(Theme.ink)
                        Button("Apagar a chave", role: .destructive) { voice.deleteKey() }
                    } else {
                        SecureField("Chave da API", text: $keyText)
                            .textContentType(.password)
                            .autocorrectionDisabled()
                            .textInputAutocapitalization(.never)
                        Button("Guardar no Keychain") {
                            voice.saveKey(keyText)
                            keyText = ""
                        }
                        .disabled(keyText.trimmingCharacters(in: .whitespaces).isEmpty)
                    }
                } header: {
                    Text("ElevenLabs")
                } footer: {
                    Text(voice.hasKey
                         ? "Frases novas saem da ElevenLabs, com a boca sincronizada pelas marcas de tempo de cada letra. As frases gravadas continuam tocando sem internet."
                         : "Sem chave, o Cogu fala só as frases gravadas na voz dele (funciona sem internet). Use uma chave restrita a texto para fala, com limite de créditos.")
                }

                Section("Voz") {
                    TextField("Id da voz", text: $voiceText)
                        .autocorrectionDisabled()
                        .textInputAutocapitalization(.never)
                        .font(.body.monospaced())
                        .onSubmit { commitVoice() }
                    TextField("Frase", text: $phrase, axis: .vertical)
                        .lineLimit(1...3)
                    Button {
                        commitVoice()
                        let text = phrase
                        Task { await voice.say(text) }
                    } label: {
                        Label("Falar", systemImage: "play.fill")
                    }
                    .disabled(phrase.trimmingCharacters(in: .whitespaces).isEmpty || voice.isSpeaking)
                    if let err = voice.lastError {
                        Label(err, systemImage: "exclamationmark.triangle.fill")
                            .foregroundStyle(Theme.orange)
                            .font(.footnote)
                    }
                }

                Section("Frases gravadas (\(voice.phrasebook.entries.count))") {
                    ForEach(voice.phrasebook.entries.prefix(40), id: \.file) { e in
                        Button(e.text) { Task { await voice.say(e.text) } }
                            .foregroundStyle(Theme.ink)
                    }
                }
            }
            .navigationTitle("Voz do Cogu")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .confirmationAction) {
                    Button("OK") {
                        commitVoice()
                        dismiss()
                    }
                }
            }
            .onAppear { voiceText = voice.voiceId }
        }
        .fontDesign(.rounded)
        .tint(Theme.orange)
    }

    private func commitVoice() {
        let v = voiceText.trimmingCharacters(in: .whitespaces)
        if !v.isEmpty, v != voice.voiceId { voice.voiceId = v }
    }
}
