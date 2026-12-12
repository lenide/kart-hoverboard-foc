plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
    id("org.jetbrains.kotlin.plugin.compose")
}

// Version from the CI (tag "v5.1.0" -> 5.1.0), local builds: 5.1.2-dev
val appVersion: String = (System.getenv("APP_VERSION") ?: "5.2.0-dev").removePrefix("v")
val appCode: Int = (System.getenv("GITHUB_RUN_NUMBER") ?: "1").toInt()

android {
    namespace = "io.github.lenide.letelemetryos"
    compileSdk = 35

    defaultConfig {
        applicationId = "io.github.lenide.letelemetryos"
        minSdk = 26
        targetSdk = 35
        versionCode = appCode
        versionName = appVersion
    }

    // One fixed key in the repository: every build (CI or local) can be installed over the previous one.
    // It protects nothing - it only keeps the signature the same.
    signingConfigs {
        create("shared") {
            storeFile = rootProject.file("keystore/letelemetryos.jks")
            storePassword = "letelemetryos"
            keyAlias = "letelemetryos"
            keyPassword = "letelemetryos"
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = true
            isShrinkResources = true
            proguardFiles(getDefaultProguardFile("proguard-android-optimize.txt"), "proguard-rules.pro")
            signingConfig = signingConfigs.getByName("shared")
        }
        debug {
            signingConfig = signingConfigs.getByName("shared")
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions {
        jvmTarget = "17"
    }
    buildFeatures {
        compose = true
    }
    lint {
        abortOnError = false
        checkReleaseBuilds = false
    }
}

dependencies {
    val composeBom = platform("androidx.compose:compose-bom:2024.12.01")
    implementation(composeBom)
    implementation("androidx.core:core-ktx:1.15.0")
    implementation("androidx.activity:activity-compose:1.9.3")
    implementation("androidx.lifecycle:lifecycle-runtime-ktx:2.8.7")
    implementation("androidx.compose.ui:ui")
    implementation("androidx.compose.foundation:foundation")
    implementation("androidx.compose.material3:material3")
    implementation("androidx.compose.material:material-icons-extended")
    implementation("org.osmdroid:osmdroid-android:6.1.20")      // OpenStreetMap map (no API key)
}
