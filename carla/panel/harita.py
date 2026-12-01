# -*- coding: utf-8 -*-
"""Harita sahnesi öğeleri: engel, araç oku ve fare/klavye kısayollu görünüm."""
from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import Qt

from ortak import yaw_norm


class EngelOgesi(QtWidgets.QGraphicsRectItem):
    def __init__(self, panel, veri, boyut):
        uz, gen = boyut
        super().__init__(-uz / 2, -gen / 2, uz, gen)
        self.panel, self.veri = panel, veri
        kat = veri['tip'].split('.')[0]
        renk = {'static': QtGui.QColor(255, 140, 0), 'vehicle': QtGui.QColor(60, 140, 255),
                'walker': QtGui.QColor(220, 60, 200)}.get(kat, QtGui.QColor(255, 200, 0))
        self.setBrush(QtGui.QBrush(renk))
        self.setPen(QtGui.QPen(QtGui.QColor(30, 30, 30), 0))
        self.setZValue(10)
        burun = QtWidgets.QGraphicsLineItem(0, 0, uz / 2 + 0.4, 0, self)   # yön göstergesi
        burun.setPen(QtGui.QPen(QtGui.QColor(20, 20, 20), 0))
        self.setPos(veri['x'], veri['y'])
        self.setRotation(veri.get('yaw', 0.0))
        self.setFlags(self.ItemIsSelectable | self.ItemIsMovable | self.ItemSendsGeometryChanges)
        self.setToolTip(veri['tip'])

    def itemChange(self, change, value):
        if change == self.ItemPositionHasChanged:
            self.veri['x'], self.veri['y'] = round(self.pos().x(), 2), round(self.pos().y(), 2)
            self.veri.pop('z', None)
            self.panel.engel_degisti(self)
        elif change == self.ItemSelectedHasChanged:
            self.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255) if self.isSelected() else QtGui.QColor(30, 30, 30), 0))
        return super().itemChange(change, value)

    def dondur(self, derece):
        self.veri['yaw'] = round(yaw_norm(self.veri.get('yaw', 0.0) + derece), 1)
        self.setRotation(self.veri['yaw'])
        self.panel.engel_degisti(self)


class AracOgesi(QtWidgets.QGraphicsPolygonItem):
    """Araç (ok biçimli). Başlangıç noktası ve canlı ego için."""

    def __init__(self, renk, uz=4.0, gen=1.8):
        p = QtGui.QPolygonF([QtCore.QPointF(-uz / 2, -gen / 2), QtCore.QPointF(uz / 2 - 0.8, -gen / 2),
                             QtCore.QPointF(uz / 2, 0), QtCore.QPointF(uz / 2 - 0.8, gen / 2),
                             QtCore.QPointF(-uz / 2, gen / 2)])
        super().__init__(p)
        self.setBrush(QtGui.QBrush(renk))
        self.setPen(QtGui.QPen(QtGui.QColor(0, 0, 0), 0))
        self.setZValue(20)


class HaritaGorunumu(QtWidgets.QGraphicsView):
    tiklandi = QtCore.pyqtSignal(float, float, bool)    # x, y, başlangıç modu mu
    fare = QtCore.pyqtSignal(float, float)

    def __init__(self, panel):
        super().__init__()
        self.panel = panel
        self.setScene(QtWidgets.QGraphicsScene(self))
        self.setRenderHint(QtGui.QPainter.Antialiasing)
        self.setTransformationAnchor(self.AnchorUnderMouse)
        self.setBackgroundBrush(QtGui.QColor(70, 95, 60))
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)
        self._kaydir = None
        self._bas = None
        self.b_basili = False

    def wheelEvent(self, e):
        if e.modifiers() & Qt.ShiftModifier:
            self.panel.secili_dondur(15 if e.angleDelta().y() > 0 else -15)
            return
        k = 1.25 if e.angleDelta().y() > 0 else 0.8
        self.scale(k, k)

    def mousePressEvent(self, e):
        if e.button() == Qt.RightButton:
            oge = self.itemAt(e.pos())
            if isinstance(oge, QtWidgets.QGraphicsLineItem):
                oge = oge.parentItem()
            if isinstance(oge, EngelOgesi):
                self.panel.engel_sil(oge)
                return
            self._kaydir = e.pos()
            self.setCursor(Qt.ClosedHandCursor)
            return
        if e.button() == Qt.LeftButton:
            self._bas = e.pos()
            oge = self.itemAt(e.pos())
            if isinstance(oge, QtWidgets.QGraphicsLineItem) and isinstance(oge.parentItem(), EngelOgesi):
                oge = oge.parentItem()
            if not isinstance(oge, EngelOgesi) or self.b_basili:
                p = self.mapToScene(e.pos())
                self.scene().clearSelection()
                self.tiklandi.emit(p.x(), p.y(), self.b_basili)
                return
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        p = self.mapToScene(e.pos())
        self.fare.emit(p.x(), p.y())
        if self._kaydir is not None:
            d = e.pos() - self._kaydir
            self._kaydir = e.pos()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - d.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - d.y())
            return
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if e.button() == Qt.RightButton and self._kaydir is not None:
            self._kaydir = None
            self.setCursor(Qt.ArrowCursor)
            return
        super().mouseReleaseEvent(e)

    def keyPressEvent(self, e):
        if e.key() in (Qt.Key_Delete, Qt.Key_Backspace):
            for o in list(self.scene().selectedItems()):
                if isinstance(o, EngelOgesi):
                    self.panel.engel_sil(o)
        elif e.key() == Qt.Key_Q:
            self.panel.secili_dondur(-15)
        elif e.key() == Qt.Key_E:
            self.panel.secili_dondur(15)
        elif e.key() == Qt.Key_B and not e.isAutoRepeat():
            self.b_basili = True
            self.setCursor(Qt.CrossCursor)
        else:
            super().keyPressEvent(e)

    def keyReleaseEvent(self, e):
        if e.key() == Qt.Key_B and not e.isAutoRepeat():
            self.b_basili = False
            self.setCursor(Qt.ArrowCursor)
        super().keyReleaseEvent(e)
