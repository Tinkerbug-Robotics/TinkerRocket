package com.tinkerbug.tinkerrocket.app

import android.app.Activity
import android.content.Context
import android.content.Intent
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.graphics.Typeface
import android.os.Bundle
import android.os.CancellationSignal
import android.os.ParcelFileDescriptor
import android.print.PageRange
import android.print.PrintAttributes
import android.print.PrintDocumentAdapter
import android.print.PrintDocumentInfo
import android.print.PrintManager
import android.print.pdf.PrintedPdfDocument
import android.text.Layout
import android.text.StaticLayout
import android.text.TextPaint
import com.tinkerbug.tinkerrocket.protocol.OwnerCode
import com.tinkerbug.tinkerrocket.session.OwnerCopy
import java.io.FileOutputStream
import java.io.IOException

/** The owner code on its way out of the app: as a message, and on paper.  iOS: OwnerCodeActions, OwnerCodePrint. */
internal object OwnerCodeOut {

    fun share(context: Context, code: String, from: String?) {
        val send = Intent(Intent.ACTION_SEND).setType("text/plain")
            .putExtra(Intent.EXTRA_TEXT, OwnerCopy.message(code, from))
        context.startActivity(Intent.createChooser(send, null))
    }

    /** The page for the flight box. */
    fun print(activity: Activity, code: String, from: String?) {
        activity.getSystemService(PrintManager::class.java)
            ?.print("Tinker Rocket ${OwnerCopy.OWNER_CODE}", Document(activity, code, from), null)
    }

    /** [width] across; the text and the code keep their size on Letter and A4, and shrink on less. */
    fun draw(canvas: Canvas, width: Int, code: String, from: String?) {
        val scale = minOf(1f, width / 468f)
        var y = 0f
        fun write(text: String, size: Float, face: Typeface, gap: Float) {
            val paint = TextPaint(Paint.ANTI_ALIAS_FLAG).apply {
                textSize = size * scale
                typeface = face
                color = Color.BLACK
            }
            val layout = StaticLayout.Builder.obtain(text, 0, text.length, paint, width)
                .setAlignment(Layout.Alignment.ALIGN_CENTER).build()
            canvas.save()
            canvas.translate(0f, y)
            layout.draw(canvas)
            canvas.restore()
            y += layout.height + gap * scale
        }
        val bold = Typeface.DEFAULT_BOLD
        write("Tinker Rocket ${OwnerCopy.OWNER_CODE}", 24f, bold, gap = 4f)
        if (from != null) write(from, 18f, Typeface.DEFAULT, gap = 0f)
        y += 24 * scale
        write(OwnerCode.shown(code), 48f, Typeface.create(Typeface.MONOSPACE, Typeface.BOLD), gap = 24f)
        // Squares, not a picture: sharp at any size.  One shape, so that no seam
        // shows between them.
        val squares = QrCode.squares(OwnerCopy.message(code, from, forQr = true))
        val side = 260 * scale / squares.width
        val left = (width - side * squares.width) / 2
        val ink = Path()
        for (row in 0 until squares.height) {
            for (column in 0 until squares.width) {
                if (!squares[column, row]) continue
                val x = left + column * side
                ink.addRect(x, y + row * side, x + side, y + (row + 1) * side, Path.Direction.CW)
            }
        }
        canvas.drawPath(ink, Paint().apply { color = Color.BLACK })
        y += side * squares.height + 12 * scale
        write(OwnerCopy.PRINT_BODY, 14f, Typeface.DEFAULT, gap = 0f)
    }

    private class Document(
        private val activity: Activity, private val code: String, private val from: String?,
    ) : PrintDocumentAdapter() {
        private var paper: PrintAttributes? = null

        override fun onLayout(
            old: PrintAttributes?, new: PrintAttributes, cancel: CancellationSignal?, callback: LayoutResultCallback,
            extras: Bundle?,
        ) {
            if (cancel?.isCanceled == true) return callback.onLayoutCancelled()
            paper = new
            callback.onLayoutFinished(
                PrintDocumentInfo.Builder("Owner Code.pdf")
                    .setContentType(PrintDocumentInfo.CONTENT_TYPE_DOCUMENT).setPageCount(1).build(),
                old != new,
            )
        }

        override fun onWrite(
            pages: Array<out PageRange>?, destination: ParcelFileDescriptor, cancel: CancellationSignal?,
            callback: WriteResultCallback,
        ) {
            val document = PrintedPdfDocument(activity, paper ?: return callback.onWriteFailed(null))
            try {
                val page = document.startPage(0)
                draw(page.canvas, page.info.contentRect.width(), code, from)
                document.finishPage(page)
                FileOutputStream(destination.fileDescriptor).use(document::writeTo)
                callback.onWriteFinished(arrayOf(PageRange.ALL_PAGES))
            } catch (e: IOException) {
                callback.onWriteFailed(e.localizedMessage)
            } finally {
                document.close()
            }
        }
    }
}
