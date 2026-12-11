// PC 版。シリアルポート（ST-Link の仮想 COM）から読む部分だけを持つ。
plugins {
    alias(libs.plugins.kotlin.jvm)
    alias(libs.plugins.kotlin.compose)
    alias(libs.plugins.compose.multiplatform)
}

dependencies {
    implementation(project(":shared"))
    implementation(compose.desktop.currentOs)
    implementation(compose.material3)
    implementation(libs.coroutines.swing)
    implementation(libs.jserialcomm)
}

compose.desktop {
    application {
        mainClass = "vehicle.MainKt"
    }
}
