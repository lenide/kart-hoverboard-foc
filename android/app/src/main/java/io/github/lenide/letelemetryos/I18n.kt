package io.github.lenide.letelemetryos

import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue

/**
 * App language. English is the default; German can be picked in Setup -> App.
 * Composables that call tr() recompose when the language changes (Lang.de is Compose state).
 */
object Lang {
    var de by mutableStateOf(false)
}

fun tr(en: String, de: String): String = if (Lang.de) de else en
