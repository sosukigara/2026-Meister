plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
}

android {
    namespace = "com.meister.vision"
    compileSdk = 35

    defaultConfig {
        applicationId = "com.meister.vision"
        // TODO: confirm OPPO A5 2020 Android version (assumed Android 10 / API 29).
        minSdk = 29
        targetSdk = 35
        versionCode = 8
        versionName = "0.2.7"
        // Target Snapdragon 665 (arm64) only to avoid bundling all onnxruntime ABIs.
        ndk {
            abiFilters += "arm64-v8a"
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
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
        viewBinding = true
    }
}

dependencies {
    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.appcompat)
    implementation(libs.androidx.activity.ktx)
    implementation(libs.androidx.lifecycle.runtime)
    implementation(libs.camerax.core)
    implementation(libs.camerax.camera2)
    implementation(libs.camerax.lifecycle)
    implementation(libs.camerax.view)
    // Requires full onnxruntime AAR; mobile build fails with ORT_INVALID_ARGUMENT on standard ONNX.
    implementation(libs.onnxruntime.android)
    testImplementation(libs.junit)
}
